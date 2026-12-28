#include "ps2_driver/ps2_calibration.h"
#include "ps2_driver/ps2_controller.h"
#include "ps2_driver/ps2_hardware.h"
#include "ps2_driver/ps2_parser.h"
#include "ps2_driver/ps2_types.h"

#include <gtest/gtest.h>

#include <chrono>
#include <deque>
#include <memory>
#include <string>
#include <vector>

namespace ps2_driver
{
namespace
{

class MockPS2Hardware : public IPS2Hardware
{
public:
  bool open_succeeds = true;
  bool connected_flag = true;
  bool is_open = false;
  int open_calls = 0;
  int close_calls = 0;
  std::deque<std::pair<ReadResult, HardwarePacket>> rx_queue;

  bool open() override
  {
    ++open_calls;
    if (!open_succeeds)
    {
      is_open = false;
      return false;
    }
    is_open = true;
    return true;
  }

  void close() override
  {
    if (is_open)
    {
      ++close_calls;
    }
    is_open = false;
  }

  bool isOpen() const override { return is_open; }

  ReadResult readPacket(HardwarePacket& out_packet) override
  {
    if (!is_open)
    {
      return ReadResult::DISCONNECTED;
    }
    if (rx_queue.empty())
    {
      return ReadResult::NO_DATA;
    }
    auto item = rx_queue.front();
    rx_queue.pop_front();
    out_packet = item.second;
    if (item.first == ReadResult::DISCONNECTED)
    {
      is_open = false;
    }
    return item.first;
  }

  bool checkConnected() override
  {
    if (!connected_flag)
    {
      is_open = false;
      return false;
    }
    return is_open;
  }

  std::string getDeviceInfo() const override { return "MockPS2Device"; }
  std::string getLastError() const override { return open_succeeds ? "" : "Device absent"; }
  uint8_t getNumAxes() const override { return 6; }
  uint8_t getNumButtons() const override { return 12; }

  void pushJsEvents(const std::vector<JsEventData>& events, uint64_t ts_us = 1000)
  {
    HardwarePacket pkt;
    pkt.format = PacketFormat::LINUX_JS_EVENTS;
    pkt.js_events = events;
    pkt.timestamp_us = ts_us;
    rx_queue.emplace_back(ReadResult::OK, pkt);
  }

  void pushSerialFrame(const std::vector<uint8_t>& bytes, uint64_t ts_us = 1000)
  {
    HardwarePacket pkt;
    pkt.format = PacketFormat::SERIAL_PS2_FRAME;
    pkt.raw_bytes = bytes;
    pkt.timestamp_us = ts_us;
    rx_queue.emplace_back(ReadResult::OK, pkt);
  }
};

// TC-01: Startup without PS2 device does not crash and reports disconnected
TEST(PS2DriverTest, TC01_StartupWithoutHardwareNoCrash)
{
  auto mock_ptr = new MockPS2Hardware();
  mock_ptr->open_succeeds = false;
  std::unique_ptr<IPS2Hardware> hw(mock_ptr);

  PS2Controller ctrl(std::move(hw));
  EXPECT_FALSE(ctrl.init(1000000ULL));
  EXPECT_FALSE(ctrl.isConnected());
  EXPECT_FALSE(ctrl.hasValidData());
  EXPECT_EQ(ctrl.getConnectionState(), ConnectionState::DISCONNECTED);

  // Periodic update should not crash
  ctrl.update(1500000ULL);
  EXPECT_FALSE(ctrl.hasValidData());
}

// TC-02: Connect controller and detect mode
TEST(PS2DriverTest, TC02_ConnectAndDetectMode)
{
  auto mock_ptr = new MockPS2Hardware();
  mock_ptr->pushSerialFrame({0x73, 0xFF, 0xFF, 128, 128, 128, 128}, 1000000ULL);
  std::unique_ptr<IPS2Hardware> hw(mock_ptr);

  PS2Controller ctrl(std::move(hw));
  EXPECT_TRUE(ctrl.init(1000000ULL));
  EXPECT_TRUE(ctrl.isConnected());
  EXPECT_FALSE(ctrl.hasValidData());  // Not yet received packet

  ctrl.update(1020000ULL);
  EXPECT_TRUE(ctrl.hasValidData());
  EXPECT_EQ(ctrl.getMode(), ControllerMode::ANALOG);
}

// TC-03: Read 4 analog axes with inversion and clamping
TEST(PS2DriverTest, TC03_ReadFourAnalogAxesAndInvert)
{
  auto mock_ptr = new MockPS2Hardware();
  mock_ptr->pushJsEvents({
    {true, false, 0, 16384},   // LX ~ +0.5
    {true, false, 1, -32767},  // LY -> inverted -> +1.0
    {true, false, 2, -16384},  // RX ~ -0.5
    {true, false, 3, 32767}    // RY -> inverted -> -1.0
  }, 1000000ULL);
  std::unique_ptr<IPS2Hardware> hw(mock_ptr);

  PS2Calibration calib;
  for (std::size_t i = 0; i < 4; ++i)
  {
    AxisCalibrationConfig cfg;
    cfg.min_val = -32767;
    cfg.center = 0;
    cfg.max_val = 32767;
    cfg.deadzone = 0.0f;
    cfg.invert = (i == 1 || i == 3);  // Invert Y axes
    calib.setAxisConfig(i, cfg);
  }

  PS2Controller ctrl(std::move(hw), ParserConfig(), calib);
  ASSERT_TRUE(ctrl.init(1000000ULL));
  ctrl.update(1020000ULL);

  const auto& axes = ctrl.getAxes();
  ASSERT_EQ(axes.size(), 4u);
  EXPECT_NEAR(axes[0], 0.5f, 0.01f);
  EXPECT_NEAR(axes[1], 1.0f, 0.01f);
  EXPECT_NEAR(axes[2], -0.5f, 0.01f);
  EXPECT_NEAR(axes[3], -1.0f, 0.01f);
}

// TC-04: Read buttons, edge detection (press vs hold vs release), and hat D-Pad
TEST(PS2DriverTest, TC04_ReadButtonsAndEdges)
{
  auto mock_ptr = new MockPS2Hardware();
  // Frame 1: Cross pressed, Up pressed via hat axis 5
  mock_ptr->pushJsEvents({
    {false, false, 0, 1},      // Cross = 1
    {true, false, 5, -32767}   // D-Pad Up = 1
  }, 1000000ULL);
  // Frame 2: Cross still held, Up released
  mock_ptr->pushJsEvents({
    {false, false, 0, 1},
    {true, false, 5, 0}
  }, 1020000ULL);
  // Frame 3: Cross released
  mock_ptr->pushJsEvents({
    {false, false, 0, 0}
  }, 1040000ULL);

  std::unique_ptr<IPS2Hardware> hw(mock_ptr);
  PS2Controller ctrl(std::move(hw));
  ASSERT_TRUE(ctrl.init(1000000ULL));

  // Frame 1: Just pressed
  ctrl.update(1000000ULL);
  EXPECT_TRUE(ctrl.isButtonHeld(ButtonIndex::CROSS));
  EXPECT_TRUE(ctrl.isButtonJustPressed(ButtonIndex::CROSS));
  EXPECT_FALSE(ctrl.isButtonJustReleased(ButtonIndex::CROSS));
  EXPECT_TRUE(ctrl.isButtonHeld(ButtonIndex::UP));

  // Frame 2: Held (not just pressed)
  ctrl.update(1020000ULL);
  EXPECT_TRUE(ctrl.isButtonHeld(ButtonIndex::CROSS));
  EXPECT_FALSE(ctrl.isButtonJustPressed(ButtonIndex::CROSS));
  EXPECT_FALSE(ctrl.isButtonHeld(ButtonIndex::UP));
  EXPECT_TRUE(ctrl.isButtonJustReleased(ButtonIndex::UP));

  // Frame 3: Released
  ctrl.update(1040000ULL);
  EXPECT_FALSE(ctrl.isButtonHeld(ButtonIndex::CROSS));
  EXPECT_TRUE(ctrl.isButtonJustReleased(ButtonIndex::CROSS));
}

// TC-05: Center stability and deadzone filtering
TEST(PS2DriverTest, TC05_CenterDeadzoneZeroOutput)
{
  PS2Calibration calib;
  AxisCalibrationConfig cfg;
  cfg.min_val = 0;
  cfg.center = 128;
  cfg.max_val = 255;
  cfg.deadzone = 0.12f;
  calib.setAxisConfig(0, cfg);

  // Jitter around center (+/- 0.08) must output exact 0.0f
  EXPECT_FLOAT_EQ(calib.normalizeAxis(0, 128), 0.0f);
  EXPECT_FLOAT_EQ(calib.normalizeAxis(0, 138), 0.0f);
  EXPECT_FLOAT_EQ(calib.normalizeAxis(0, 118), 0.0f);
}

// TC-06: Full stick travel reaches +/-1.0 and clamps out-of-range raw values
TEST(PS2DriverTest, TC06_FullTravelAndClamping)
{
  PS2Calibration calib;
  AxisCalibrationConfig cfg;
  cfg.min_val = -30000;
  cfg.center = 0;
  cfg.max_val = 30000;
  cfg.deadzone = 0.10f;
  calib.setAxisConfig(0, cfg);

  EXPECT_FLOAT_EQ(calib.normalizeAxis(0, 30000), 1.0f);
  EXPECT_FLOAT_EQ(calib.normalizeAxis(0, -30000), -1.0f);
  // Out-of-bounds raw values must be strictly clamped to [-1.0, 1.0]
  EXPECT_FLOAT_EQ(calib.normalizeAxis(0, 32767), 1.0f);
  EXPECT_FLOAT_EQ(calib.normalizeAxis(0, -32767), -1.0f);
}

// TC-07: Disconnect marks disconnected, invalidates data, and clears stuck buttons
TEST(PS2DriverTest, TC07_DisconnectClearsButtonsAndStatus)
{
  auto mock_ptr = new MockPS2Hardware();
  mock_ptr->pushJsEvents({{false, false, 0, 1}}, 1000000ULL);  // Cross pressed
  std::unique_ptr<IPS2Hardware> hw(mock_ptr);

  PS2Controller ctrl(std::move(hw));
  ASSERT_TRUE(ctrl.init(1000000ULL));
  ctrl.update(1010000ULL);
  ASSERT_TRUE(ctrl.hasValidData());
  ASSERT_TRUE(ctrl.isButtonHeld(ButtonIndex::CROSS));

  // Simulate physical unplug
  mock_ptr->connected_flag = false;
  ctrl.update(1020000ULL);

  EXPECT_FALSE(ctrl.isConnected());
  EXPECT_FALSE(ctrl.hasValidData());
  EXPECT_EQ(ctrl.getConnectionState(), ConnectionState::DISCONNECTED);
  EXPECT_FALSE(ctrl.isButtonHeld(ButtonIndex::CROSS));  // Never stuck pressed
}

// TC-08: Reconnect restores operation and increments reconnect_count
TEST(PS2DriverTest, TC08_ReconnectRestoresOperation)
{
  auto mock_ptr = new MockPS2Hardware();
  mock_ptr->pushJsEvents({{true, false, 0, 10000}}, 1000000ULL);
  std::unique_ptr<IPS2Hardware> hw(mock_ptr);

  ControllerConfig ctrl_cfg;
  ctrl_cfg.reconnect_interval_sec = 0.5;

  PS2Controller ctrl(std::move(hw), ParserConfig(), PS2Calibration(), ctrl_cfg);
  ASSERT_TRUE(ctrl.init(1000000ULL));
  ctrl.update(1020000ULL);
  ASSERT_TRUE(ctrl.hasValidData());

  // Disconnect
  mock_ptr->connected_flag = false;
  mock_ptr->open_succeeds = false;
  ctrl.update(1040000ULL);
  EXPECT_FALSE(ctrl.isConnected());

  // Plug back in after reconnect interval
  mock_ptr->connected_flag = true;
  mock_ptr->open_succeeds = true;
  mock_ptr->pushJsEvents({{true, false, 0, 0}}, 2000000ULL);
  ctrl.update(2000000ULL);  // Reopens device
  EXPECT_TRUE(ctrl.isConnected());

  ctrl.update(2020000ULL);  // Reads packet
  EXPECT_TRUE(ctrl.hasValidData());
  EXPECT_EQ(ctrl.getDiagnostics().reconnect_count, 1u);
}

// TC-09: Polling & processing throughput easily exceeds 50 Hz target
TEST(PS2DriverTest, TC09_FiftyHzUpdateThroughput)
{
  auto mock_ptr = new MockPS2Hardware();
  for (int i = 0; i < 100; ++i)
  {
    mock_ptr->pushJsEvents({{true, false, 0, static_cast<int16_t>(i * 100)}},
                           static_cast<uint64_t>(1000000 + i * 20000));
  }
  std::unique_ptr<IPS2Hardware> hw(mock_ptr);

  PS2Controller ctrl(std::move(hw));
  ASSERT_TRUE(ctrl.init(1000000ULL));

  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < 100; ++i)
  {
    ctrl.update(static_cast<uint64_t>(1000000 + i * 20000));
  }
  const auto t1 = std::chrono::steady_clock::now();
  const double elapsed_ms =
      std::chrono::duration<double, std::milli>(t1 - t0).count();

  // 100 updates (2 seconds of 50Hz operation) should take well under 50 ms of CPU time
  EXPECT_LT(elapsed_ms, 50.0);
  EXPECT_TRUE(ctrl.hasValidData());
}

// TC-10: Invalid packets, timeout handling, and clean shutdown
TEST(PS2DriverTest, TC10_InvalidPacketsTimeoutAndShutdown)
{
  auto mock_ptr = new MockPS2Hardware();
  // Push invalid serial frame (bad length/mode 0xFF)
  mock_ptr->pushSerialFrame({0xFF, 0xFF, 0xFF, 128, 128, 128, 128}, 1000000ULL);
  std::unique_ptr<IPS2Hardware> hw(mock_ptr);

  ControllerConfig ctrl_cfg;
  ctrl_cfg.data_timeout_sec = 0.2;

  PS2Controller ctrl(std::move(hw), ParserConfig(), PS2Calibration(), ctrl_cfg);
  ASSERT_TRUE(ctrl.init(1000000ULL));

  // Invalid packet must be discarded and increment comm_error_count
  ctrl.update(1020000ULL);
  EXPECT_FALSE(ctrl.hasValidData());
  EXPECT_EQ(ctrl.getDiagnostics().comm_error_count, 1u);

  // Exceed timeout without valid data -> TIMEOUT state
  ctrl.update(1300000ULL);
  EXPECT_EQ(ctrl.getConnectionState(), ConnectionState::TIMEOUT);
  EXPECT_FALSE(ctrl.hasValidData());

  // Clean shutdown
  ctrl.shutdown();
  EXPECT_FALSE(mock_ptr->isOpen());
}

}  // namespace
}  // namespace ps2_driver

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
