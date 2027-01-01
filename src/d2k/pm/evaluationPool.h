#ifndef INCevaluationPool_h
#define INCevaluationPool_h

#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <messages.h>

class configuration;

/** Evaluates configurations on several threads. Each thread has its own
 * evaluator, and its own copy of the variables that belong to a simulation (see
 * globals.h; they are thread_local). The results come in the order in which the
 * configurations were submitted, and the random numbers of an evaluation only
 * depend on the ID of the configuration. So the results of the optimizer don't
 * depend on which thread is faster.
 *
 * The evaluators have no display, and only know the global variables from their
 * own parameter file. */
class evaluationPool {
 public:
  /** Starts the threads, and creates the evaluators.
   * @param evalFile the evaluators' parameter file
   * @param logBase the threads log to <logBase>0.log, <logBase>1.log, ...
   * @return NULL if that failed; the reason is in the logs */
  static std::unique_ptr<evaluationPool> create(
      int numThreads, const std::string &evalFile,
      const metricSpecifierList &metrics, const std::string &logBase);

  /// Waits for the evaluations that have started, and drops the others.
  ~evaluationPool(void);

  int numThreads(void) const { return int(threads.size()); }

  /** Adds a copy of cfg to the configurations to evaluate.
   * @param useMetric for each metric, whether it is needed now */
  void submit(const configuration &cfg, const char *useMetric);

  /// number of configurations whose results next() has not returned yet
  int numPending(void) const { return int(jobs.size()); }

  /** Waits for the result of the configuration that was submitted first, which
   * must exist.
   * @return 0 if the evaluators' parameter file has errors */
  int next(evaluationResult *result);

 private:
  struct job {
    std::unique_ptr<configuration> cfg;
    std::vector<char> useMetric;
    evaluationResult result;
    bool done = false;
    bool ok = true;
  };

  evaluationPool(void) = default;
  void run(const std::string &evalFile, const metricSpecifierList &metrics,
           const std::string &logFile);

  std::vector<std::thread> threads;
  std::mutex mutex;
  std::condition_variable changed;  // for the calling thread
  std::condition_variable wake;     // for the others

  // Only the calling thread changes the list of jobs. The others get theirs
  // from 'waiting'; a deque keeps the addresses of its elements.
  std::deque<job> jobs;
  std::deque<job *> waiting;
  int numReady = 0;
  int numFailed = 0;
  bool stopping = false;
};

#endif /* INCevaluationPool_h */
