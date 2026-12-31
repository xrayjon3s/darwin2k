//////////////////////////////////////////////////////////////////////
//
// Darwin2K - simulation and automated synthesis for robotics
// Copyright (C) 2000 P. Chris Leger
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place - Suite 330,
// Boston, MA  02111-1307, USA.
//
//////////////////////////////////////////////////////////////////////

#include <messageLink.h>

// These have a constant SO_DEBUG, which is a macro in sys/socket.h.
#include <log.h>
#include <messages.h>
#include <systemIncs.h>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>

namespace {

struct messageHeader {
  uint32_t magic;
  int32_t id;
  uint32_t size;
};

const uint32_t MAGIC = 0x44324b31;  // changes with the format of messages
const int NAME_ID = -1;             // the first message in both directions
const double WRITE_TIMEOUT = 30;

struct addressList {
  addrinfo *first = nullptr;
  int error;

  addressList(const std::string &host, int port, int flags) {
    addrinfo hints = {};
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_flags = flags;
    error = getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints,
                        &first);
  }
  ~addressList(void) {
    if (first) freeaddrinfo(first);
  }
};

void setOptions(int fd) {
  const int on = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));
  // notice computers that disappear
  setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &on, sizeof(on));
#ifdef TCP_KEEPIDLE
  const int idle = 60, interval = 15, count = 4;
  setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
  setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &interval, sizeof(interval));
  setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &count, sizeof(count));
#endif
  fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
  fcntl(fd, F_SETFD, FD_CLOEXEC);
}

/// getSecs() is only for whole seconds
double now(void) {
  std::chrono::duration<double> t =
      std::chrono::steady_clock::now().time_since_epoch();
  return t.count();
}

int milliseconds(double seconds) {
  return static_cast<int>(std::ceil(std::clamp(seconds, 0.0, 1e6) * 1000));
}

}  // namespace

messageLink::messageLink(const std::string &name)
    : name_(name.substr(0, MAX_NAME)) {}

messageLink::~messageLink(void) { close(); }

void messageLink::close(void) {
  for (const auto &c : connections_) ::close(c->fd);
  connections_.clear();
  if (listenFd_ >= 0) ::close(listenFd_);
  listenFd_ = -1;
}

int messageLink::listen(const std::string &address, int port) {
  addressList addresses(address, port, AI_PASSIVE);
  if (addresses.error) {
    logError("messageLink::listen");
    logPrintf("  %s: %s\n", address.c_str(), gai_strerror(addresses.error));
    return 0;
  }
  for (addrinfo *a = addresses.first; a; a = a->ai_next) {
    int fd = socket(a->ai_family, a->ai_socktype, a->ai_protocol);
    if (fd < 0) continue;
    const int on = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
    sockaddr_storage actual;
    socklen_t length = sizeof(actual);
    if (bind(fd, a->ai_addr, a->ai_addrlen) == 0 && ::listen(fd, 128) == 0 &&
        getsockname(fd, reinterpret_cast<sockaddr *>(&actual), &length) == 0) {
      setOptions(fd);
      listenFd_ = fd;
      listening_ = true;
      port_ = ntohs(actual.ss_family == AF_INET6
                        ? reinterpret_cast<sockaddr_in6 *>(&actual)->sin6_port
                        : reinterpret_cast<sockaddr_in *>(&actual)->sin_port);
      return 1;
    }
    const int error = errno;
    ::close(fd);
    errno = error;
  }
  logError("messageLink::listen");
  logPrintf("  can't listen at %s, port %d: %s\n", address.c_str(), port,
            strerror(errno));
  return 0;
}

int messageLink::connect(const std::string &host, int port, double timeout) {
  const double end = now() + timeout;
  while (true) {
    addressList addresses(host, port, 0);
    for (addrinfo *a = addresses.first; a; a = a->ai_next) {
      int fd = socket(a->ai_family, a->ai_socktype, a->ai_protocol);
      if (fd < 0) continue;
      if (::connect(fd, a->ai_addr, a->ai_addrlen) != 0) {
        ::close(fd);
        continue;
      }
      setOptions(fd);
      connections_.push_back(std::make_unique<connection>());
      connections_.back()->fd = fd;
      write(connections_.back().get(), NAME_ID, name_);
      // The other side answers with its name if it accepts ours.
      while (!connections_.empty() && peers().empty() && now() < end) {
        poll(end - now());
      }
      if (!peers().empty()) return 1;
      close();
    }
    if (now() >= end) return 0;
    usleep(200000);
  }
}

std::vector<std::string> messageLink::peers(void) const {
  std::vector<std::string> names;
  for (const auto &c : connections_) {
    if (!c->dead && !c->name.empty()) names.push_back(c->name);
  }
  return names;
}

messageLink::connection *messageLink::find(const std::string &peer) const {
  for (const auto &c : connections_) {
    if (!c->dead && !peer.empty() && c->name == peer) return c.get();
  }
  return nullptr;
}

int messageLink::isConnected(const std::string &peer) const {
  return find(peer) != nullptr;
}

int messageLink::send(const std::string &peer, int id,
                      const std::string &data) {
  connection *c = find(peer);
  return c && write(c, id, data);
}

void messageLink::sendToAll(int id) {
  for (const auto &c : connections_) {
    if (!c->dead && !c->name.empty()) write(c.get(), id, "");
  }
}

int messageLink::receive(int id, std::string *data, double timeout,
                         std::string *from) {
  const double end = now() + timeout;
  std::deque<message> &queue = queues_[id];
  poll(0);
  while (queue.empty()) {
    const double left = end - now();
    if (left <= 0) return 0;
    // Nobody is left who could send something.
    if (!listening_ && connections_.empty()) return 0;
    poll(left);
  }
  if (data) *data = std::move(queue.front().data);
  if (from) *from = std::move(queue.front().from);
  queue.pop_front();
  return 1;
}

void messageLink::idle(double seconds) {
  const double end = now() + seconds;
  do {
    poll(end - now());
  } while (now() < end);
}

int messageLink::poll(double timeout) {
  removeDead();
  std::vector<pollfd> fds;
  for (const auto &c : connections_) fds.push_back({c->fd, POLLIN, 0});
  if (listenFd_ >= 0) fds.push_back({listenFd_, POLLIN, 0});
  if (::poll(fds.data(), fds.size(), milliseconds(timeout)) <= 0) return 0;

  const size_t n = connections_.size();
  for (size_t i = 0; i < n; i++) {
    if (fds[i].revents) read(connections_[i].get());
  }
  if (fds.size() > n && fds[n].revents) acceptAll();
  removeDead();
  return 1;
}

void messageLink::acceptAll(void) {
  int fd;
  while ((fd = accept(listenFd_, nullptr, nullptr)) >= 0) {
    setOptions(fd);
    connections_.push_back(std::make_unique<connection>());
    connections_.back()->fd = fd;
  }
}

void messageLink::read(connection *c) {
  char buffer[65536];
  while (!c->dead) {
    const ssize_t n = recv(c->fd, buffer, sizeof(buffer), 0);
    if (n > 0) {
      c->input.append(buffer, n);
      // What has arrived before the end still counts.
      parse(c);
    } else if (n < 0 && errno == EINTR) {
      continue;
    } else {
      if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK)) c->dead = true;
      return;
    }
  }
}

void messageLink::parse(connection *c) {
  size_t pos = 0;
  while (!c->dead && c->input.size() - pos >= sizeof(messageHeader)) {
    messageHeader header;
    memcpy(&header, c->input.data() + pos, sizeof(header));
    // Before a program has said its name, it can't send anything else.
    const bool isName = header.id == NAME_ID;
    if (header.magic != MAGIC || header.size > MAX_SIZE ||
        isName != c->name.empty() || (isName && header.size > MAX_NAME)) {
      logWarning("messageLink");
      logPrintf("  dropping a connection that sent a bad message\n");
      c->dead = true;
      return;
    }
    if (c->input.size() - pos < sizeof(header) + header.size) break;
    std::string data = c->input.substr(pos + sizeof(header), header.size);
    pos += sizeof(header) + header.size;
    if (!isName) {
      queues_[header.id].push_back({c->name, std::move(data)});
    } else if (data.empty() || find(data)) {
      logWarning("messageLink");
      logPrintf("  there already is a connection with the name '%s'\n",
                data.c_str());
      c->dead = true;
    } else {
      if (listening_) write(c, NAME_ID, name_);
      c->name = std::move(data);
    }
  }
  c->input.erase(0, pos);
}

bool messageLink::write(connection *c, int id, const std::string &data) {
  if (data.size() > MAX_SIZE) {
    logError("messageLink::send");
    logPrintf("  message %d is too long\n", id);
    return false;
  }
  const messageHeader header = {MAGIC, id, static_cast<uint32_t>(data.size())};
  std::string bytes(reinterpret_cast<const char *>(&header), sizeof(header));
  bytes += data;

  const double end = now() + WRITE_TIMEOUT;
  size_t sent = 0;
  while (sent < bytes.size()) {
    const ssize_t n =
        ::send(c->fd, bytes.data() + sent, bytes.size() - sent, MSG_NOSIGNAL);
    if (n >= 0) {
      sent += n;
    } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
      pollfd fd = {c->fd, POLLOUT, 0};
      if (now() >= end) {
        c->dead = true;
        return false;
      }
      ::poll(&fd, 1, milliseconds(end - now()));
    } else if (errno != EINTR) {
      // Messages that have arrived are still read before it is removed.
      read(c);
      c->dead = true;
      return false;
    }
  }
  return true;
}

void messageLink::removeDead(void) {
  auto dead = [](const std::unique_ptr<connection> &c) {
    if (c->dead) ::close(c->fd);
    return c->dead;
  };
  connections_.erase(
      std::remove_if(connections_.begin(), connections_.end(), dead),
      connections_.end());
}

void messageLink::reportBadSize(int id, size_t size, size_t expected) {
  logWarning("messageLink::receiveStruct");
  logPrintf("  message %d has %d bytes instead of %d\n", id,
            static_cast<int>(size), static_cast<int>(expected));
}

std::string packCfgMessage(const cfgMsgData &msg) {
  std::string data(reinterpret_cast<const char *>(&msg.id), sizeof(msg.id));
  data.append(msg.useMetric, sizeof(msg.useMetric));
  return data + msg.text;
}

int unpackCfgMessage(const std::string &data, cfgMsgData *msg) {
  const size_t start = sizeof(msg->id) + sizeof(msg->useMetric);
  if (data.size() < start) return 0;
  memcpy(&msg->id, data.data(), sizeof(msg->id));
  memcpy(msg->useMetric, data.data() + sizeof(msg->id), sizeof(msg->useMetric));
  msg->text = data.substr(start);
  return 1;
}

static std::string environment(const char *name, const char *otherwise) {
  const char *value = getenv(name);
  return value && *value ? value : otherwise;
}

static int pmPort(void) {
  const int port = atoi(environment("D2K_PM_PORT", "0").c_str());
  return port > 0 ? port : static_cast<int>(messageLink::DEFAULT_PORT);
}

int listenAsPM(messageLink *link) {
  return link->listen(environment("D2K_PM_LISTEN", "127.0.0.1"), pmPort());
}

int connectToPM(messageLink *link, double timeout) {
  const std::string host = environment("D2K_PM_HOST", "127.0.0.1");
  if (link->connect(host, pmPort(), timeout)) return 1;
  logError("connectToPM");
  logPrintf("  couldn't connect to the population manager at %s, port %d\n",
            host.c_str(), pmPort());
  return 0;
}
