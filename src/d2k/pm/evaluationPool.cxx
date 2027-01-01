#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <darwin2k.h>
#include <ddRandom.h>

#include <cfgEvaluation.h>
#include <evaluationPool.h>

std::unique_ptr<evaluationPool> evaluationPool::create(
    int numThreads, const std::string &evalFile,
    const metricSpecifierList &metrics, const std::string &logBase) {
  std::unique_ptr<evaluationPool> pool(new evaluationPool);
  evaluationPool *p = pool.get();
  for (int i = 0; i < numThreads; i++) {
    const std::string logFile = logBase + std::to_string(i) + ".log";
    pool->threads.emplace_back([=] { p->run(evalFile, metrics, logFile); });
  }

  std::unique_lock<std::mutex> lock(pool->mutex);
  pool->changed.wait(lock,
                     [=] { return p->numReady + p->numFailed == numThreads; });
  const int failed = pool->numFailed;
  lock.unlock();
  if (failed) {
    logError("evaluationPool::create");
    logPrintf("  couldn't create %d of %d evaluators; see %s*.log\n", failed,
              numThreads, logBase.c_str());
    return nullptr;
  }
  return pool;
}

evaluationPool::~evaluationPool(void) {
  {
    const std::lock_guard<std::mutex> lock(mutex);
    stopping = true;
    waiting.clear();
  }
  wake.notify_all();
  for (std::thread &t : threads) t.join();
}

void evaluationPool::submit(const configuration &cfg, const char *useMetric) {
  jobs.emplace_back();
  job &j = jobs.back();
  j.cfg = std::make_unique<configuration>(cfg);
  j.cfg->id = cfg.id;
  j.useMetric.assign(useMetric, useMetric + MAX_METRICS);
  {
    const std::lock_guard<std::mutex> lock(mutex);
    waiting.push_back(&j);
  }
  wake.notify_one();
}

int evaluationPool::next(evaluationResult *result) {
  {
    std::unique_lock<std::mutex> lock(mutex);
    changed.wait(lock, [this] { return jobs.front().done; });
  }
  *result = jobs.front().result;
  const bool ok = jobs.front().ok;
  jobs.pop_front();
  return ok;
}

void evaluationPool::run(const std::string &evalFile,
                         const metricSpecifierList &metrics,
                         const std::string &logFile) {
  openThreadLogFile(logFile.c_str());

  std::unique_lock<std::mutex> lock(mutex);
  // This happens with the lock, since it may load plugins, which add their
  // types to the databases. Nothing changes these later.
  std::unique_ptr<evaluator> ev = createEvaluator(evalFile.c_str(), metrics);
  if (ev) {
    ev->display.reset();
    numReady++;
  } else {
    numFailed++;
  }
  changed.notify_all();

  while (ev) {
    wake.wait(lock, [this] { return stopping || !waiting.empty(); });
    if (stopping) break;
    job *j = waiting.front();
    waiting.pop_front();
    lock.unlock();

    ddStatusFlag = DD_OK;
    seedRandom(j->cfg->id);
    j->ok = evaluateCfg(ev.get(), *j->cfg, j->useMetric.data(), &j->result) ||
            theSimParser.ok();
    logPrintf("evaluated configuration %d\n", j->cfg->id);
    j->cfg.reset();

    lock.lock();
    j->done = true;
    changed.notify_all();
  }
  lock.unlock();
  ev.reset();
  closeLogFile();
}
