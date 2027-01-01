// d2k: simulates and evaluates robots for scripts and agents. Takes one request
// from the command line, or any number as lines of JSON, and answers with JSON.
// docs/agents.md describes it.

#include <commands.h>
#include <jsonParser.h>
#include <jsonReader.h>
#include <jsonWriter.h>

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using json::Array;
using json::Object;
using json::Value;

namespace {

const char kUsage[] =
    "usage: d2k <command> [<argument>...] [--<option> <value>...]\n"
    "  d2k types                            names of all classes\n"
    "  d2k modules [<class>]                modules, and their parameters\n"
    "  d2k components <params>              names in the componentDB of a "
    "file\n"
    "  d2k check <robot>                    is it valid? its mass, joints, "
    "...\n"
    "  d2k read <robot>                     converts its file to JSON\n"
    "      --params <params>                for its componentDB and plugins;\n"
    "                                       also for types and modules\n"
    "  d2k simulate <params> <robot>...     motion of robots\n"
    "      --time_s <s> --interval_s <s> --links true\n"
    "  d2k evaluate <metrics> <params> <robot>\n"
    "      --interval_s <s> --links true    also record the motion\n"
    "  d2k serve                            requests from the standard input\n"
    "options for all commands:\n"
    "  --directory <dir>    for all file names, including those in files\n"
    "  --timeLimit_s <s>    of real time; the default is 120\n"
    "  --seed <number>      for random numbers; the default is 0\n"
    "  --id <number>        of a robot, if its file has several\n"
    "  --log true           include everything that was printed\n"
    "The output is JSON; see docs/agents.md.\n";

/// A temporary file that is deleted when it is closed.
class TempFile {
 public:
  TempFile() : file_(tmpfile()) {
    if (file_) return;
    perror("d2k: tmpfile");
    exit(2);
  }
  ~TempFile() { fclose(file_); }
  TempFile(const TempFile &) = delete;
  TempFile &operator=(const TempFile &) = delete;

  int fd() const { return fileno(file_); }
  std::string read() const {
    std::string text;
    char buffer[65536];
    ssize_t n;
    off_t pos = 0;
    while ((n = pread(fd(), buffer, sizeof buffer, pos)) > 0) {
      text.append(buffer, n);
      pos += n;
    }
    return text;
  }

 private:
  FILE *file_;
};

// Logs can have any bytes, but JSON needs UTF-8.
std::string printable(std::string text) {
  for (char &c : text) {
    if (static_cast<unsigned char>(c) >= 0x80 ||
        (static_cast<unsigned char>(c) < ' ' && c != '\n' && c != '\t')) {
      c = '?';
    }
  }
  return text;
}

/** Finds the errors and warnings in what logError() and logWarning() printed.
 * The lines that belong to them start with two spaces. */
Array findMessages(const std::string &log) {
  const size_t kMaxMessages = 50;
  struct Message {
    std::string severity, function, text;
    int count = 1;
  };
  std::vector<Message> messages;
  std::istringstream in(log);
  std::string line;
  bool inside = false;
  auto finish = [&] {
    inside = false;
    if (messages.size() < 2) return;
    const Message &last = messages.back();
    for (size_t i = 0; i + 1 < messages.size(); i++) {
      Message &m = messages[i];
      if (m.severity == last.severity && m.function == last.function &&
          m.text == last.text) {
        m.count++;
        messages.pop_back();
        return;
      }
    }
  };
  while (std::getline(in, line)) {
    bool starts = false;
    for (const char *severity : {"ERROR", "WARNING"}) {
      const std::string prefix = std::string(severity) + ": ";
      if (line.compare(0, prefix.size(), prefix)) continue;
      if (inside) finish();
      if (messages.size() >= kMaxMessages) goto done;
      std::string function = line.substr(prefix.size());
      if (!function.empty() && function.back() == ',') function.pop_back();
      Message m;
      m.severity = severity[0] == 'E' ? "error" : "warning";
      m.function = function;
      messages.push_back(m);
      inside = starts = true;
    }
    if (starts || !inside) continue;
    if (line.empty() || line.find_first_not_of('*') == std::string::npos ||
        !line.compare(0, 7, "  line ")) {
      continue;
    }
    if (line.compare(0, 2, "  ")) {
      finish();
      continue;
    }
    std::string &text = messages.back().text;
    if (!text.empty()) text += '\n';
    text += line.substr(2);
  }
done:
  if (inside) finish();
  Array a;
  for (const Message &m : messages) {
    Object o{
        {"severity", m.severity}, {"text", m.text}, {"function", m.function}};
    if (m.count > 1) o.set("count", m.count);
    a.push_back(std::move(o));
  }
  return a;
}

bool validTimeLimit(double t) { return t > 0 && t <= 1e6; }

/// Runs the request in this process, and writes the answer to a file.
[[noreturn]] void runInChild(const Value &request, int outputFd, int logFd) {
  // Don't outlive the parent.
  prctl(PR_SET_PDEATHSIG, SIGKILL);
  // exit() would move the position in the parent's input.
  dup2(open("/dev/null", O_RDONLY), STDIN_FILENO);
  dup2(logFd, STDOUT_FILENO);
  dup2(logFd, STDERR_FILENO);
  setvbuf(stdout, nullptr, _IOLBF, 1 << 16);
  // Errors that repeat in each step must not fill the disk.
  const rlimit limit = {256 << 20, 256 << 20};
  setrlimit(RLIMIT_FSIZE, &limit);
  const rlimit noCore = {0, 0};
  setrlimit(RLIMIT_CORE, &noCore);

  const json::Reader reader(request);
  // answer() uses these, and ignores them if they are wrong
  reader.optionalChild("requestId").markUsed();
  bool wantLog;
  reader.getOptional("log", &wantLog);
  double timeLimit;
  if (reader.getOptional("timeLimit_s", &timeLimit) &&
      !validTimeLimit(timeLimit)) {
    reader.child("timeLimit_s").addError("must be between 0 and 1e6");
  }
  std::string directory;
  Value result;
  if (reader.getOptional("directory", &directory) && chdir(directory.c_str())) {
    reader.child("directory")
        .addError("could not change to " + directory + ": " + strerror(errno));
  }
  if (reader.ok()) result = runCommand(reader);

  Object answer;
  Array errors;
  // The position in the request says less than the path.
  auto add = [&errors](json::Error e) {
    e.line = e.column = 0;
    errors.push_back(e.toString());
  };
  for (const json::Error &e : reader.errors()) add(e);
  // A misspelled option would have no effect, which is hard to notice.
  if (errors.empty()) {
    for (const json::Error &e : reader.unused()) add(e);
  }
  if (errors.empty() && result.isNull()) {
    errors.push_back("the command failed; see the messages");
  }
  if (errors.empty()) {
    answer.set("result", std::move(result));
  } else {
    answer.set("errors", std::move(errors));
  }
  json::Error error;
  const auto text = json::write(answer, json::WriteOptions(), &error);
  fflush(stdout);
  if (!text) {
    fprintf(stderr, "d2k: %s\n", error.toString().c_str());
    _exit(3);
  }
  FILE *out = fdopen(outputFd, "w");
  const bool written =
      fwrite(text->data(), 1, text->size(), out) == text->size() &&
      !fflush(out);
  // The program's own cleanup isn't needed.
  _exit(written ? 0 : 3);
}

/** Carries out a request in a new process, so that it can't change anything
 * for later ones, whatever happens. */
Object answer(const Value &request) {
  Object result;
  double timeLimit = 120;
  bool wantLog = false;
  if (request.isObject()) {
    const Object &o = request.asObject();
    if (const Value *id = o.find("requestId")) result.set("requestId", *id);
    if (const Value *v = o.find("timeLimit_s")) {
      if (v->isNumber()) timeLimit = v->asDouble();
    }
    if (const Value *v = o.find("log")) wantLog = v->isBool() && v->asBool();
  }
  if (!validTimeLimit(timeLimit)) timeLimit = 120;

  TempFile output, log;
  // ends when the child does
  int alive[2];
  if (pipe(alive)) {
    perror("d2k: pipe");
    exit(2);
  }
  fflush(stdout);
  const pid_t pid = fork();
  if (pid < 0) {
    perror("d2k: fork");
    exit(2);
  }
  if (!pid) {
    close(alive[0]);
    runInChild(request, output.fd(), log.fd());
  }
  close(alive[1]);
  pollfd p = {alive[0], POLLIN, 0};
  int ready;
  do {
    ready = poll(&p, 1, static_cast<int>(std::ceil(timeLimit * 1000)));
  } while (ready < 0 && errno == EINTR);
  const bool timedOut = ready == 0;
  if (timedOut) kill(pid, SIGKILL);
  close(alive[0]);
  int status = 0;
  while (waitpid(pid, &status, 0) < 0 && errno == EINTR) {
  }

  bool ok = false;
  std::string failure;
  if (timedOut) {
    std::ostringstream text;
    text << "stopped after the time limit of " << timeLimit << " s";
    failure = text.str();
  } else if (WIFSIGNALED(status)) {
    failure =
        std::string("the simulator crashed: ") + strsignal(WTERMSIG(status));
  } else {
    json::Error error;
    const auto value =
        json::parse(output.read(), json::ParseOptions::json(), &error);
    if (value && value->isObject()) {
      for (const json::Member &m : value->asObject()) {
        ok = ok || m.key == "result";
      }
      result.set("ok", ok);
      for (const json::Member &m : value->asObject()) {
        result.set(m.key, m.value);
      }
    } else {
      failure = "the simulator gave up; see the messages";
    }
  }
  if (!failure.empty()) {
    result.set("ok", false);
    result.set("errors", Array{failure});
  }
  const std::string text = printable(log.read());
  Array messages = findMessages(text);
  if (!messages.empty()) result.set("messages", std::move(messages));
  if (wantLog) {
    result.set("log", text);
  } else if (!failure.empty()) {
    const size_t kTail = 2000;
    result.set("log", text.substr(text.size() - std::min(text.size(), kTail)));
  }
  return result;
}

void print(const Object &answer, const json::WriteOptions &options) {
  json::Error error;
  auto text = json::write(answer, options, &error);
  if (!text)
    text = "{\"ok\":false,\"errors\":[\"could not write the answer\"]}";
  printf("%s\n", text->c_str());
  fflush(stdout);
}

int serve() {
  std::string line;
  while (std::getline(std::cin, line)) {
    if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
    json::Error error;
    const auto request = json::parse(line, json::ParseOptions::json(), &error);
    Object result;
    if (request) {
      result = answer(*request);
    } else {
      result = Object{{"ok", false}, {"errors", Array{error.toString()}}};
    }
    print(result, json::WriteOptions());
  }
  return 0;
}

/// numbers and booleans as such, and anything else as a string
Value optionValue(const std::string &text) {
  json::Error error;
  const auto value = json::parse(text, json::ParseOptions::json(), &error);
  if (value && (value->isNumber() || value->isBool())) return *value;
  return text;
}

/// Finds the plugins when the program runs from the build directory.
void findPlugins() {
  char path[4096];
  const ssize_t n = readlink("/proc/self/exe", path, sizeof path);
  if (n <= 0 || n == sizeof path) return;
  std::string dir(path, n);
  dir = dir.substr(0, dir.rfind('/')) + "/../plugins";
  // keeps the value of the user, if there is one
  if (!access(dir.c_str(), X_OK)) setenv("D2K_MODULE_DIR", dir.c_str(), 0);
}

int usageError(const std::string &message) {
  fprintf(stderr, "d2k: %s\n\n%s", message.c_str(), kUsage);
  return 2;
}

}  // namespace

int main(int argc, char *argv[]) {
  std::vector<std::string> args;
  Object request;
  for (int i = 1; i < argc; i++) {
    const std::string arg = argv[i];
    if (arg == "--help" || arg == "-h" || arg == "help") {
      printf("%s", kUsage);
      return 0;
    }
    if (arg.compare(0, 2, "--")) {
      args.push_back(arg);
      continue;
    }
    if (i + 1 == argc) return usageError(arg + " needs a value");
    request.set(arg.substr(2), optionValue(argv[++i]));
  }
  if (args.empty()) return usageError("there is no command");
  const std::string command = args[0];
  const size_t n = args.size() - 1;
  request.set("command", command);

  if (command == "serve") {
    if (n || request.size() > 1) return usageError("serve has no arguments");
  } else if (command == "modules" && n <= 1) {
    if (n) request.set("class", args[1]);
  } else if (command == "types" && !n) {
    // has no arguments
  } else if (command == "components" && n == 1) {
    request.set("params", args[1]);
  } else if ((command == "check" || command == "read") && n == 1) {
    request.set("configuration", args[1]);
  } else if (command == "simulate" && n >= 2) {
    request.set("params", args[1]);
    request.set("configurations", Array(args.begin() + 2, args.end()));
  } else if (command == "evaluate" && n == 3) {
    request.set("metrics", args[1]);
    request.set("params", args[2]);
    request.set("configuration", args[3]);
  } else {
    return usageError("unknown command, or wrong number of arguments: " +
                      command);
  }

  findPlugins();
  initializeCommands();
  if (command == "serve") return serve();
  const Object result = answer(request);
  print(result, json::WriteOptions::pretty());
  return result.find("ok")->asBool() ? 0 : 1;
}
