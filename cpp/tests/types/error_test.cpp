// Exception: the code, the what() prefix and can_reconnect()
#include <cstdio>
#include <string>

#include <aidin_hand2/types/config.hpp>
#include <aidin_hand2/types/error.hpp>
#include <aidin_hand2/types/error_codes.hpp>

using namespace aidin_hand2;

namespace
{

int g_failures = 0;

void check(bool ok, const char* what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    ++g_failures;
  }
}

// Numbered without gaps, the way the error message table lists them
static_assert(error_code::kTactileOnly == 104);
static_assert(error_code::kImpedanceCutoffInvalid == 108);
static_assert(error_code::kWorkspaceClampInvalid == 113);
static_assert(error_code::kHandDestroyed == 207);
static_assert(error_code::kAutoNoHand == 309);
static_assert(error_code::kTransmitFailed == 404);
static_assert(error_code::kErrorLimitReached == 507);
static_assert(error_code::kControlLoopTerminated == 602);
static_assert(error_code::kInternalError == 902);

void test_sdk_exception()
{
  const Exception error(401, "cannot create hands: no data received from can0 within 300 ms");
  check(error.code() == 401, "code() is the number");
  check(std::string(error.what()) == "[E401] cannot create hands: no data received from can0 within 300 ms",
        "what() leads with the code");
}

// A failure about one hand names it first
void test_sdk_exception_of_a_hand()
{
  const Exception error(HandSide::Left, 401, "cannot connect hand: no data received from can0 within 300 ms");
  check(error.code() == 401, "code() is the number");
  check(std::string(error.what()) == "[left] [E401] cannot connect hand: no data received from can0 within 300 ms",
        "what() leads with the side, then the code");
}

// True for E3xx, E401, E403 and E404 only
void test_can_reconnect()
{
  const auto reconnect = [](std::uint16_t code) { return can_reconnect(Exception(code, "")); };
  check(reconnect(error_code::kInterfaceNotFound) && reconnect(error_code::kAutoNoHand), "E3xx is worth a reconnect");
  check(reconnect(error_code::kNoFirstFrame), "E401 is worth a reconnect");
  check(reconnect(error_code::kReceiveLost), "E403 is worth a reconnect");
  check(reconnect(error_code::kTransmitFailed), "E404 is worth a reconnect");
  check(!reconnect(error_code::kStopUnconfirmed), "E402 is not worth a reconnect");
  check(!reconnect(error_code::kInterfaceNameEmpty), "E1xx is not worth a reconnect");
  check(!reconnect(error_code::kNotConnected), "E2xx is not worth a reconnect");
  check(!reconnect(error_code::kStopTimeout), "E5xx is not worth a reconnect");
  check(!reconnect(error_code::kControlLoopTerminated), "E6xx is not worth a reconnect");
  check(!reconnect(error_code::kInternalError), "E9xx is not worth a reconnect");

  // The same answer from the number alone, as Diagnostics::error_code holds it in Faulted
  check(can_reconnect(error_code::kReceiveLost) && can_reconnect(error_code::kInterfaceDown),
        "E403 and E3xx as numbers are worth a reconnect");
  check(!can_reconnect(error_code::kErrorLimitReached) && !can_reconnect(std::uint16_t{0}),
        "E507 and 0 as numbers are not worth a reconnect");
}

// HandConfig's codes, written in its public header, match the table
void test_hand_config_codes()
{
  try {
    HandConfig config{"", HandSide::Left, HandModel::Gen2};
    check(false, "empty interface_name throws");
  } catch (const Exception& error) {
    check(error.code() == error_code::kInterfaceNameEmpty, "empty interface_name code");
    check(std::string(error.what()) == "[E101] cannot create HandConfig: interface_name must not be empty",
          "a config error has no side, as no hand exists yet");
  }
  try {
    HandConfig config{"can0", static_cast<HandSide>(9), HandModel::Gen2};
    check(false, "invalid hand_side throws");
  } catch (const Exception& error) {
    check(error.code() == error_code::kHandSideInvalid, "invalid hand_side code");
  }
  try {
    HandConfig config{"can0", HandSide::Left, static_cast<HandModel>(9)};
    check(false, "invalid hand_model throws");
  } catch (const Exception& error) {
    check(error.code() == error_code::kHandModelInvalid, "invalid hand_model code");
  }
}

}  // namespace

int main()
{
  test_sdk_exception();
  test_sdk_exception_of_a_hand();
  test_can_reconnect();
  test_hand_config_codes();

  if (g_failures == 0) std::printf("error: all checks passed\n");
  return g_failures == 0 ? 0 : 1;
}
