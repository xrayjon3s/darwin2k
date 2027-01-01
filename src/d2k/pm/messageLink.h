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

#ifndef INCmessageLink_h
#define INCmessageLink_h

#include <cstring>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

/** Messages between the population manager and other programs, over TCP. The
 * population manager listens, and the others connect to it, so the others can't
 * talk to each other.
 *
 * A message has a number (see messages.h) and data. Messages with the same
 * number arrive in the order in which they were sent. Structures are sent as
 * they are in memory, so all programs must be built for the same architecture.
 *
 * There is no authentication or encryption: listen only on networks where you
 * trust all computers.
 */
class messageLink {
 public:
  enum { DEFAULT_PORT = 7462, MAX_SIZE = 1 << 20, MAX_NAME = 99 };

  /// the name by which the other side knows this program
  explicit messageLink(const std::string &name);
  ~messageLink(void);
  messageLink(const messageLink &) = delete;
  messageLink &operator=(const messageLink &) = delete;

  /** Accepts connections to an address of this computer. If port is 0, the
   * system chooses one: see port(). Returns 0 if there is an error. */
  int listen(const std::string &address, int port);
  int port(void) const { return port_; }

  /** Connects to a program that listens. Tries again for up to the given number
   * of seconds. */
  int connect(const std::string &host, int port, double timeout);

  /// the names of the programs that are connected
  std::vector<std::string> peers(void) const;
  int isConnected(const std::string &peer) const;

  /** Sends to a program by name; the name of the one that listens is
   * PM_NAME. Returns 0 if it isn't connected. */
  int send(const std::string &peer, int id, const std::string &data = "");
  void sendToAll(int id);

  /** Gets the next message with this number. Waits up to the given number of
   * seconds. Returns 0 if there was none.
   * @param from  receives the name of the sender */
  int receive(int id, std::string *data, double timeout = 0,
              std::string *from = nullptr);

  /// sends a structure
  template <class T>
  int sendStruct(const std::string &peer, int id, const T &t) {
    static_assert(std::is_trivially_copyable<T>::value,
                  "can't be sent as it is in memory");
    return send(peer, id,
                std::string(reinterpret_cast<const char *>(&t), sizeof(T)));
  }

  /// Receives a structure. Drops messages that have another size.
  template <class T>
  int receiveStruct(int id, T *t, double timeout = 0,
                    std::string *from = nullptr) {
    static_assert(std::is_trivially_copyable<T>::value,
                  "can't be sent as it is in memory");
    std::string data;
    if (!receive(id, &data, timeout, from)) return 0;
    if (data.size() != sizeof(T)) {
      reportBadSize(id, data.size(), sizeof(T));
      return 0;
    }
    memcpy(static_cast<void *>(t), data.data(), sizeof(T));
    return 1;
  }

  /// handles the network for some time
  void idle(double seconds);

  void close(void);

 private:
  struct connection {
    int fd = -1;
    std::string name;   // empty until the other side has sent it
    std::string input;  // incomplete messages
    bool dead = false;
  };
  struct message {
    std::string from, data;
  };

  std::string name_;
  int listenFd_ = -1;
  int port_ = 0;
  bool listening_ = false;
  std::vector<std::unique_ptr<connection>> connections_;
  std::map<int, std::deque<message>> queues_;

  connection *find(const std::string &peer) const;
  /// Waits for the network and reads what is there. Returns 0 on a timeout.
  int poll(double timeout);
  void acceptAll(void);
  void read(connection *c);
  void parse(connection *c);
  bool write(connection *c, int id, const std::string &data);
  void removeDead(void);
  static void reportBadSize(int id, size_t size, size_t expected);
};

/// @name Where the population manager is
//@{
/** Listens at the address in the environment variable D2K_PM_LISTEN, or if that
 * isn't set, only for programs on this computer. The port is in D2K_PM_PORT. */
int listenAsPM(messageLink *link);
/// Connects to the host in D2K_PM_HOST, or to this computer.
int connectToPM(messageLink *link, double timeout);
//@}

#endif /* INCmessageLink_h */
