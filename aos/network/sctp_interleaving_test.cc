#include <poll.h>

#include <chrono>
#include <cstdlib>
#include <optional>
#include <string>
#include <string_view>
#include <thread>

#include "absl/flags/declare.h"
#include "absl/flags/flag.h"
#include "absl/flags/reflection.h"
#include "absl/log/absl_check.h"
#include "absl/log/absl_log.h"
#include "gtest/gtest.h"

#include "aos/network/sctp_client.h"
#include "aos/network/sctp_lib.h"
#include "aos/network/sctp_server.h"
#include "aos/realtime.h"
#include "aos/time/time.h"

// These tests need I-DATA, which needs `sysctl -w net.sctp.intl_enable=1`.
// They skip without it, unless --sctp_idata=idata makes that fatal.  The BUILD
// file passes that under --config=running_in_ci, since CI's executors have
// I-DATA turned on, so the tests can't quietly stop running there.
//
// The sysctl is per network namespace, so they can be run without changing
// anything for the rest of the machine with:
//   unshare -Urn sh -c 'ip link set lo up mtu 1500;
//       ip link add d0 type dummy; ip addr add 192.0.2.2/24 dev d0;
//       ip link set d0 up; sysctl -qw net.sctp.intl_enable=1;
//       bazel-bin/aos/network/sctp_interleaving_test'

ABSL_DECLARE_FLAG(aos::message_bridge::SctpIDataMode, sctp_idata);

namespace aos::message_bridge::testing {

namespace {

constexpr int kStreams = 3;
constexpr int kLowStream = 1;
constexpr int kHighStream = 2;
// Lower values are higher priority with SCTP_SS_PRIO.
constexpr uint16_t kLowPriority = 200;
constexpr uint16_t kHighPriority = 10;

constexpr size_t kLargeSize = 512 * 1024;

// Long enough for sendmsg to finish and the start of the message to go out
// before it expires, including on slow machines.
constexpr int kExpiringTtlMs = 400;

// Returns the stream a partial delivery event is for.  Headers from before
// I-DATA (Linux 4.16) don't have it, and the tests which look at it skip there
// anyway.
uint16_t PartialDeliveryStream(const struct sctp_pdapi_event &event) {
#ifdef SCTP_INTERLEAVING_SUPPORTED
  return event.pdapi_stream;
#else
  (void)event;
  return 0;
#endif
}

int LocalPort(int fd) {
  struct sockaddr_storage addr;
  socklen_t len = sizeof(addr);
  ABSL_PCHECK(
      getsockname(fd, reinterpret_cast<struct sockaddr *>(&addr), &len) == 0);
  if (addr.ss_family == AF_INET6) {
    return ntohs(reinterpret_cast<struct sockaddr_in6 *>(&addr)->sin6_port);
  }
  ABSL_CHECK_EQ(addr.ss_family, AF_INET);
  return ntohs(reinterpret_cast<struct sockaddr_in *>(&addr)->sin_port);
}

template <typename T>
aos::unique_c_ptr<Message> ReadBlocking(T *sctp) {
  while (true) {
    struct pollfd pfd = {.fd = sctp->fd(), .events = POLLIN, .revents = 0};
    const int result = poll(&pfd, 1, 5000);
    ABSL_PCHECK(result >= 0);
    ABSL_CHECK_GT(result, 0) << ": Timed out waiting for SCTP data";
    aos::unique_c_ptr<Message> message = sctp->Read();
    if (message) {
      return message;
    }
  }
}

template <typename T>
sctp_assoc_t WaitForCommUp(T *sctp) {
  while (true) {
    aos::unique_c_ptr<Message> message = ReadBlocking(sctp);
    std::optional<sctp_assoc_t> assoc_id;
    if (message->message_type == Message::kNotification) {
      const union sctp_notification *snp =
          reinterpret_cast<const union sctp_notification *>(message->data());
      if (snp->sn_header.sn_type == SCTP_ASSOC_CHANGE &&
          snp->sn_assoc_change.sac_state == SCTP_COMM_UP) {
        assoc_id = snp->sn_assoc_change.sac_assoc_id;
      }
    }
    sctp->FreeMessage(std::move(message));
    if (assoc_id.has_value()) {
      return *assoc_id;
    }
  }
}

// A large message whose contents depend on seed, so messages can be told apart
// and any mixing of them shows up.
std::string MakeLargeMessage(int seed = 0) {
  std::string data(kLargeSize, '\0');
  for (size_t i = 0; i < data.size(); ++i) {
    data[i] = static_cast<char>(i * 31 + (i >> 8) + seed * 101);
  }
  return data;
}

class SctpInterleavingTest : public ::testing::Test {
 public:
  SctpInterleavingTest()
      : server_(kStreams, "127.0.0.1", 0),
        client_("127.0.0.1", LocalPort(server_.fd()), kStreams, "127.0.0.1",
                0) {}

  void SetUp() override {
    if (!client_.interleaving()) {
      GTEST_SKIP() << "Needs sysctl -w net.sctp.intl_enable=1";
    }

    server_.SetMaxReadSize(kLargeSize + 100);
    // Kernel accounting for loopback's huge chunks means a message takes up
    // much more of the send buffer than its size, and nothing else can be sent
    // when it runs out.
    server_.SetMaxWriteSize(4 * kLargeSize);
    client_.SetMaxReadSize(kLargeSize + 100);
    client_.SetMaxWriteSize(kLargeSize + 100);
    // A partial message per stream, and one being read.
    client_.SetPoolSize(kStreams + 1);
    // Keep the receive window small so a large message spends its time in the
    // send queue, where the stream scheduler can do something about it.
    int rcvbuf = 131072;
    ABSL_PCHECK(setsockopt(client_.fd(), SOL_SOCKET, SO_RCVBUF, &rcvbuf,
                           sizeof(rcvbuf)) == 0);

    // The kernel refuses data on an association it is only starting to set up
    // when using I-DATA, so this takes more than one try.
    while (!client_.Send(0, "connect", 0)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    assoc_id_ = WaitForCommUp(&server_);
    client_.SetAssociationId(WaitForCommUp(&client_));

    server_.SetPriorityScheduler(assoc_id_);
    ABSL_CHECK(server_.SetStreamPriority(assoc_id_, kLowStream, kLowPriority));
    ABSL_CHECK(
        server_.SetStreamPriority(assoc_id_, kHighStream, kHighPriority));
  }

 protected:
  SctpServer server_;
  SctpClient client_;
  sctp_assoc_t assoc_id_ = 0;
};

}  // namespace

// Tests that a small high priority message gets ahead of a large message which
// is being sent already, and that the large message makes it through intact
// after being read out of the kernel in pieces.
TEST_F(SctpInterleavingTest, SmallMessageOvertakesLargeMessage) {
  const std::string large = MakeLargeMessage();
  ASSERT_TRUE(server_.Send(large, assoc_id_, kLowStream, 0));
  ASSERT_TRUE(server_.Send("small", assoc_id_, kHighStream, 0));

  bool got_small = false;
  while (true) {
    aos::unique_c_ptr<Message> message = ReadBlocking(&client_);
    if (message->message_type != Message::kMessage) {
      client_.FreeMessage(std::move(message));
      continue;
    }
    if (message->header.rcvinfo.rcv_sid == kHighStream) {
      EXPECT_EQ(message->size, 5u);
      got_small = true;
      client_.FreeMessage(std::move(message));
      continue;
    }
    ASSERT_EQ(message->header.rcvinfo.rcv_sid, kLowStream);
    EXPECT_TRUE(got_small) << "The large message arrived first";
    EXPECT_GT(message->partial_deliveries, 0)
        << "The large message wasn't delivered in pieces";
    ASSERT_EQ(message->size, large.size());
    EXPECT_EQ(std::string_view(reinterpret_cast<const char *>(message->data()),
                               message->size),
              large);
    client_.FreeMessage(std::move(message));
    break;
  }
}

// Tests that we recover when a large message expires while it's being delivered
// in pieces, including that later messages on that stream are complete.
//
// No released kernel passes this with loopback's default 64k MTU, which is what
// CI has: the rest of the stream never arrives.  They do with a 1500 byte MTU.
// The fix is in the SCTP I-DATA series headed for net, so this stays disabled
// until it has made it into the stable kernels CI runs on.  Run it with
// --gtest_also_run_disabled_tests.
TEST_F(SctpInterleavingTest, DISABLED_ExpiredPartialMessage) {
  const std::string expiring = MakeLargeMessage(1);
  const std::string large = MakeLargeMessage(2);
  // Fills up the receive window, which is enough for the kernel to start
  // delivering the message.  The rest then waits on us to read it, and expires.
  ASSERT_TRUE(server_.Send(expiring, assoc_id_, kLowStream,
                           /*time_to_live=*/kExpiringTtlMs));
  std::this_thread::sleep_for(std::chrono::milliseconds(3 * kExpiringTtlMs));

  // Once we read what's there, the sender finds out the rest has expired.
  ASSERT_TRUE(server_.Send(large, assoc_id_, kLowStream, 0));
  while (true) {
    aos::unique_c_ptr<Message> message = ReadBlocking(&client_);
    if (message->message_type != Message::kMessage) {
      client_.FreeMessage(std::move(message));
      continue;
    }
    ASSERT_EQ(message->size, large.size());
    EXPECT_EQ(message->header.rcvinfo.rcv_ssn, 1) << "The first one expired";
    EXPECT_EQ(std::string_view(reinterpret_cast<const char *>(message->data()),
                               message->size),
              large);
    client_.FreeMessage(std::move(message));
    break;
  }
}

// Tests that when a message expires, a message being delivered in pieces on
// another stream isn't affected.  They are interleaved in TSN space, so what
// the sender says to skip has to be matched up by stream.
//
// This reads from the socket directly because ReadMessage keeps going until it
// has a whole message, and this needs to stop part way through.
//
// No released kernel passes this yet: the receiver stops delivering data on
// both streams.  The fix is in the SCTP I-DATA series headed for net, so this
// stays disabled until it has made it into the stable kernels CI runs on.  Run
// it with --gtest_also_run_disabled_tests.
TEST_F(SctpInterleavingTest, DISABLED_ExpiredMessageBesideLiveMessage) {
  const std::string large = MakeLargeMessage(1);
  const std::string expiring = MakeLargeMessage(2);
  std::string low_stream;
  bool low_stream_done = false;
  std::string high_stream;
  bool high_stream_done = false;

  // Returns the number of bytes of message data read.
  const auto read_some = [&]() {
    struct pollfd pfd = {.fd = client_.fd(), .events = POLLIN, .revents = 0};
    ABSL_CHECK_GT(poll(&pfd, 1, 5000), 0)
        << ": Timed out waiting for SCTP data";
    char buffer[4096];
    char control[CMSG_SPACE(sizeof(struct sctp_rcvinfo))];
    struct iovec iov = {.iov_base = buffer, .iov_len = sizeof(buffer)};
    struct msghdr msg = {};
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1;
    msg.msg_control = control;
    msg.msg_controllen = sizeof(control);
    const ssize_t size = recvmsg(client_.fd(), &msg, 0);
    ABSL_PCHECK(size >= 0);
    if (msg.msg_flags & MSG_NOTIFICATION) {
      const union sctp_notification *snp =
          reinterpret_cast<const union sctp_notification *>(buffer);
      ABSL_CHECK(snp->sn_header.sn_type != SCTP_ASSOC_CHANGE ||
                 snp->sn_assoc_change.sac_state == SCTP_COMM_UP)
          << ": Lost the association";
      if (snp->sn_header.sn_type == SCTP_PARTIAL_DELIVERY_EVENT &&
          snp->sn_pdapi_event.pdapi_indication ==
              SCTP_PARTIAL_DELIVERY_ABORTED &&
          PartialDeliveryStream(snp->sn_pdapi_event) == kHighStream) {
        high_stream.clear();
      }
      return ssize_t{0};
    }
    struct cmsghdr *cmsg = CMSG_FIRSTHDR(&msg);
    ABSL_CHECK(cmsg != nullptr);
    ABSL_CHECK_EQ(cmsg->cmsg_type, SCTP_RCVINFO);
    const struct sctp_rcvinfo *info =
        reinterpret_cast<const struct sctp_rcvinfo *>(CMSG_DATA(cmsg));
    if (info->rcv_sid == kLowStream) {
      low_stream.append(buffer, size);
      low_stream_done = msg.msg_flags & MSG_EOR;
    } else if (info->rcv_sid == kHighStream) {
      high_stream.append(buffer, size);
      high_stream_done = msg.msg_flags & MSG_EOR;
    }
    return size;
  };

  // Fills up the receive window, which is enough for the kernel to start
  // delivering the message.
  ASSERT_TRUE(server_.Send(large, assoc_id_, kLowStream, 0));
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  ASSERT_TRUE(server_.Send(expiring, assoc_id_, kHighStream,
                           /*time_to_live=*/kExpiringTtlMs));

  // Making some room lets out part of the higher priority message, and the rest
  // of it then waits on us and expires.
  ssize_t read = 0;
  while (read < 32 * 1024) {
    read += read_some();
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(3 * kExpiringTtlMs));

  while (!low_stream_done) {
    read_some();
  }
  EXPECT_EQ(low_stream, large);

  // The message after the one which expired should be all we get on its stream.
  ASSERT_TRUE(server_.Send("small", assoc_id_, kHighStream, 0));
  while (!high_stream_done) {
    read_some();
  }
  EXPECT_EQ(high_stream, "small");
}

// Tests that sending to a peer which never answers doesn't hold up the thread
// for the kernel's handshake timeouts.
TEST(SctpInterleavingBlackholeTest, FirstSendDoesNotBlock) {
  // Nothing answers on 192.0.2.0/24 (TEST-NET-1).
  SctpClient client("192.0.2.1", 12345, kStreams, "0.0.0.0", 0);
  if (!client.interleaving()) {
    GTEST_SKIP() << "Needs sysctl -w net.sctp.intl_enable=1";
  }
  const auto start = aos::monotonic_clock::now();
  client.Send(0, "connect", 0);
  EXPECT_LT(aos::monotonic_clock::now() - start, std::chrono::seconds(1));
}

// Tests that with --sctp_idata=idata, a peer which doesn't do I-DATA gets
// disconnected, and is never reported as having come up.
TEST(SctpIDataModeTest, DisconnectsPeerWithoutIData) {
  absl::FlagSaver flag_saver;
  absl::SetFlag(&FLAGS_sctp_idata, SctpIDataMode::kAuto);
  {
    SctpClient probe("127.0.0.1", 12345, kStreams, "127.0.0.1", 0);
    if (!probe.interleaving()) {
      GTEST_SKIP() << "Needs sysctl -w net.sctp.intl_enable=1";
    }
  }
  absl::SetFlag(&FLAGS_sctp_idata, SctpIDataMode::kIData);
  SctpServer server(kStreams, "127.0.0.1", 0);
  // Like the message bridge, so reading doesn't allocate.
  server.SetPoolSize(kStreams + 1);

  // A peer which doesn't ask for I-DATA, and wants to hear about its
  // association.
  const int peer = socket(AF_INET, SOCK_SEQPACKET, IPPROTO_SCTP);
  ABSL_PCHECK(peer != -1);
  struct sctp_event_subscribe events;
  memset(&events, 0, sizeof(events));
  events.sctp_association_event = 1;
  ABSL_PCHECK(setsockopt(peer, IPPROTO_SCTP, SCTP_EVENTS, &events,
                         sizeof(events)) == 0);
  struct sockaddr_in server_address;
  memset(&server_address, 0, sizeof(server_address));
  server_address.sin_family = AF_INET;
  server_address.sin_port = htons(LocalPort(server.fd()));
  server_address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  ABSL_PCHECK(sendto(peer, "hi", 2, 0,
                     reinterpret_cast<struct sockaddr *>(&server_address),
                     sizeof(server_address)) == 2);

  // The server reports the refusal once, and passes on nothing else about the
  // peer: not it coming up, not the message which came in with the handshake,
  // and not it going away.  Reading the server is also what gets it to notice
  // and disconnect the peer.
  int refusals = 0;
  // Anything else the server passed on, recorded without allocating since
  // this runs as realtime, and checked afterwards.
  int unexpected = 0;
  int unexpected_type = -1;
  int unexpected_notification = -1;
  const auto read_server = [&]() {
    aos::unique_c_ptr<Message> message = server.Read();
    if (message == nullptr) {
      return;
    }
    if (message->message_type == Message::kIDataRefused) {
      ++refusals;
    } else {
      ++unexpected;
      unexpected_type = static_cast<int>(message->message_type);
      if (message->message_type == Message::kNotification) {
        const union sctp_notification *snp =
            reinterpret_cast<const union sctp_notification *>(message->data());
        unexpected_notification = snp->sn_header.sn_type;
      }
    }
    server.FreeMessage(std::move(message));
  };

  bool lost = false;
  {
    // The bridge refuses peers on a realtime thread, where allocating is
    // fatal.
    aos::ScopedRealtimeRestorer restore_realtime;
    aos::MarkRealtime(true);
    const auto give_up = aos::monotonic_clock::now() + std::chrono::seconds(5);
    while (!lost) {
      ASSERT_LT(aos::monotonic_clock::now(), give_up)
          << "The peer wasn't disconnected";
      struct pollfd pfds[2] = {
          {.fd = server.fd(), .events = POLLIN, .revents = 0},
          {.fd = peer, .events = POLLIN, .revents = 0},
      };
      ABSL_PCHECK(poll(pfds, 2, 100) >= 0);
      if (pfds[0].revents & POLLIN) {
        read_server();
      }
      if (pfds[1].revents & POLLIN) {
        char buffer[512];
        struct iovec iov = {.iov_base = buffer, .iov_len = sizeof(buffer)};
        struct msghdr msg = {};
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1;
        ABSL_PCHECK(recvmsg(peer, &msg, 0) >= 0);
        if (msg.msg_flags & MSG_NOTIFICATION) {
          const union sctp_notification *snp =
              reinterpret_cast<const union sctp_notification *>(buffer);
          lost = snp->sn_header.sn_type == SCTP_ASSOC_CHANGE &&
                 snp->sn_assoc_change.sac_state == SCTP_COMM_LOST;
        }
      }
    }

    // Including after it's gone.
    const auto end =
        aos::monotonic_clock::now() + std::chrono::milliseconds(500);
    while (aos::monotonic_clock::now() < end) {
      struct pollfd pfd = {.fd = server.fd(), .events = POLLIN, .revents = 0};
      if (poll(&pfd, 1, 50) > 0) {
        read_server();
      }
    }
  }
  EXPECT_EQ(refusals, 1);
  EXPECT_EQ(unexpected, 0) << "The server passed on a message of type "
                           << unexpected_type << " (notification "
                           << unexpected_notification
                           << ") from the refused peer";
  close(peer);
}

}  // namespace aos::message_bridge::testing
