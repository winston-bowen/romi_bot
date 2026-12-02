#pragma once

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>

namespace romi_bot_firmware
{
    // One of the connections to the program on the BeagleBone Blue.
    //
    // The board listens, on one port for each thing that is exchanged, and
    // serves one commander at a time. This end connects, from a thread of its
    // own, and connects again whenever the connection is lost or the board
    // was not there, or was busy with another commander.
    //
    // Records of the one type the port carries arrive whole, as the bytes of
    // the structure, and are handed to `on_record` on that thread. A link
    // with no `on_record` still reads what the board sends, so that the
    // acknowledgements of a command link do not pile up unread.
    template<class Record>
    class BoardLink
    {
    public:
        using RecordCallback = std::function<void(const Record &)>;
        // Called with true once connected and with false once the connection
        // is lost, on the link's thread and before any record of the new
        // connection.
        using ConnectionCallback = std::function<void(bool)>;

        BoardLink(std::string address, uint16_t port,
                  RecordCallback on_record = {}, ConnectionCallback on_connection = {})
        : address_{std::move(address)},
          port_{port},
          on_record_{std::move(on_record)},
          on_connection_{std::move(on_connection)}
        {
            static_assert(std::is_trivially_copyable<Record>::value,
                          "a record travels as its bytes");
        }

        ~BoardLink()
        {
            stop();
        }

        BoardLink(const BoardLink &) = delete;
        BoardLink & operator=(const BoardLink &) = delete;

        // Starts connecting. False when the address is not an IPv4 address in
        // dotted form, such as "192.168.6.2".
        bool start()
        {
            if (thread_.joinable())
            {
                return true;
            }
            board_ = {};
            board_.sin_family = AF_INET;
            board_.sin_port = htons(port_);
            if (inet_pton(AF_INET, address_.c_str(), &board_.sin_addr) != 1)
            {
                return false;
            }
            stop_requested_.store(false);
            thread_ = std::thread{&BoardLink::run, this};
            return true;
        }

        void stop()
        {
            stop_requested_.store(true);
            {
                std::lock_guard<std::mutex> lock{mutex_};
                // Ends the thread's wait on the connection; the thread is
                // the one to close it.
                if (descriptor_ >= 0)
                {
                    shutdown(descriptor_, SHUT_RDWR);
                }
            }
            retry_.notify_all();
            if (thread_.joinable())
            {
                thread_.join();
            }
        }

        // Sends one record if the link is connected, and never waits: this is
        // called from a control loop. False when there is no connection, or
        // the board is not taking what is sent.
        bool send(const Record & record)
        {
            std::lock_guard<std::mutex> lock{mutex_};
            if (descriptor_ < 0)
            {
                return false;
            }
            const ssize_t sent =
                ::send(descriptor_, &record, sizeof(Record), MSG_NOSIGNAL | MSG_DONTWAIT);
            if (sent == static_cast<ssize_t>(sizeof(Record)))
            {
                return true;
            }
            if (sent >= 0 || (errno != EAGAIN && errno != EWOULDBLOCK))
            {
                // Part of a record has gone, or the connection has failed:
                // either way it is of no further use. The thread sees this
                // and makes a new one.
                shutdown(descriptor_, SHUT_RDWR);
            }
            return false;
        }

        bool is_connected() const
        {
            return connected_.load();
        }

    private:
        static constexpr std::chrono::milliseconds connect_timeout_{250};
        static constexpr std::chrono::milliseconds retry_delay_{250};

        void run()
        {
            while (!stop_requested_.load())
            {
                const int descriptor = connect_to_board();
                if (descriptor < 0)
                {
                    wait_before_retrying();
                    continue;
                }
                {
                    std::lock_guard<std::mutex> lock{mutex_};
                    descriptor_ = descriptor;
                }
                connected_.store(true);
                if (on_connection_)
                {
                    on_connection_(true);
                }

                Record record{};
                while (receive(descriptor, record))
                {
                    if (on_record_)
                    {
                        on_record_(record);
                    }
                }

                connected_.store(false);
                {
                    std::lock_guard<std::mutex> lock{mutex_};
                    descriptor_ = -1;
                }
                close(descriptor);
                if (on_connection_)
                {
                    on_connection_(false);
                }
                // A board that has just let go, or turned this end away, is
                // not asked again at once.
                wait_before_retrying();
            }
        }

        // A connected socket, or -1 when the board did not take the
        // connection within the time allowed.
        int connect_to_board()
        {
            const int descriptor = socket(AF_INET, SOCK_STREAM, 0);
            if (descriptor < 0)
            {
                return -1;
            }
            // The attempt is made without blocking, so that it can be given a
            // time limit; the socket goes back to blocking once connected.
            const int flags = fcntl(descriptor, F_GETFL, 0);
            bool connected = flags >= 0 && fcntl(descriptor, F_SETFL, flags | O_NONBLOCK) == 0;
            if (connected)
            {
                const int result = connect(
                    descriptor, reinterpret_cast<const sockaddr *>(&board_), sizeof(board_));
                connected = result == 0 || (errno == EINPROGRESS && attempt_succeeded(descriptor));
            }
            connected = connected && fcntl(descriptor, F_SETFL, flags) == 0;
            if (!connected || stop_requested_.load())
            {
                close(descriptor);
                return -1;
            }

            // Records go out at once, and a board that has fallen silent is
            // given up after about three seconds rather than waited on.
            set_option(descriptor, IPPROTO_TCP, TCP_NODELAY, 1);
            set_option(descriptor, SOL_SOCKET, SO_KEEPALIVE, 1);
            set_option(descriptor, IPPROTO_TCP, TCP_KEEPIDLE, 1);
            set_option(descriptor, IPPROTO_TCP, TCP_KEEPINTVL, 1);
            set_option(descriptor, IPPROTO_TCP, TCP_KEEPCNT, 3);
            set_option(descriptor, IPPROTO_TCP, TCP_USER_TIMEOUT, 3000);
            return descriptor;
        }

        bool attempt_succeeded(int descriptor) const
        {
            pollfd attempt{};
            attempt.fd = descriptor;
            attempt.events = POLLOUT;
            int ready = 0;
            do
            {
                ready = poll(&attempt, 1, static_cast<int>(connect_timeout_.count()));
            }
            while (ready < 0 && errno == EINTR);
            if (ready <= 0)
            {
                return false;
            }
            int error = 0;
            socklen_t size = sizeof(error);
            return getsockopt(descriptor, SOL_SOCKET, SO_ERROR, &error, &size) == 0 && error == 0;
        }

        static void set_option(int descriptor, int level, int option, int value)
        {
            setsockopt(descriptor, level, option, &value, sizeof(value));
        }

        // Fills one record. False when the connection has ended.
        bool receive(int descriptor, Record & record) const
        {
            auto * const bytes = reinterpret_cast<unsigned char *>(&record);
            std::size_t received = 0;
            while (received < sizeof(Record) && !stop_requested_.load())
            {
                const ssize_t result = recv(descriptor, bytes + received, sizeof(Record) - received, 0);
                if (result > 0)
                {
                    received += static_cast<std::size_t>(result);
                }
                else if (result == 0 || errno != EINTR)
                {
                    return false;
                }
            }
            return received == sizeof(Record);
        }

        void wait_before_retrying()
        {
            std::unique_lock<std::mutex> lock{mutex_};
            retry_.wait_for(lock, retry_delay_, [this]() { return stop_requested_.load(); });
        }

        const std::string address_;
        const uint16_t port_;
        const RecordCallback on_record_;
        const ConnectionCallback on_connection_;
        sockaddr_in board_{};

        std::mutex mutex_;
        std::condition_variable retry_;
        int descriptor_{-1};
        std::atomic<bool> connected_{false};
        std::atomic<bool> stop_requested_{false};
        std::thread thread_;
    };
}
