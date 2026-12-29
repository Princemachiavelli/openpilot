#include "selfdrive/pandad/pandad.h"

#include <algorithm>
#include <array>
#include <bitset>
#include <cassert>
#include <cerrno>
#include <cmath>
#include <memory>
#include <thread>
#include <utility>

#include <atomic>
#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#include <unistd.h>
#endif
#include "openpilot/cereal/gen/cpp/car.capnp.h"
#include "openpilot/cereal/messaging/messaging.h"
#include "openpilot/cereal/services.h"
#include "common/ratekeeper.h"
#include "common/swaglog.h"
#include "common/timing.h"
#include "common/util.h"
#include "common/hardware/hw.h"

#define MAX_IR_PANDA_VAL 50
#define CUTOFF_IL 400
#define SATURATE_IL 1000

ExitHandler do_exit;

Panda *connect(std::string serial) {
  std::unique_ptr<Panda> panda;
  try {
    panda = std::make_unique<Panda>(serial);
  } catch (std::exception &e) {
    return nullptr;
  }

  // common panda config
  if (getenv("BOARDD_LOOPBACK")) {
    panda->set_loopback(true);
  }

  for (int i = 0; i < PANDA_CAN_CNT; i++) {
    panda->set_can_fd_auto(i, true);
  }

  if (!panda->up_to_date() && !getenv("BOARDD_SKIP_FW_CHECK")) {
    throw std::runtime_error("Panda firmware out of date. Run pandad.py to update.");
  }

  return panda.release();
}

void can_send_thread(Panda *panda, bool fake_send) {
  util::set_thread_name("pandad_can_send");

  AlignedBuffer aligned_buf;
  std::unique_ptr<SubSocket> subscriber(SubSocket::create("sendcan", false, services.at("sendcan").queue_size));
  assert(subscriber != NULL);
  subscriber->setTimeout(100);

  // run as fast as messages come in
  while (!do_exit) {
    std::unique_ptr<Message> msg(subscriber->receive());
    if (!msg) {
      continue;
    }

    capnp::FlatArrayMessageReader cmsg(aligned_buf.align(msg.get()));
    cereal::Event::Reader event = cmsg.getRoot<cereal::Event>();

    // Don't send if older than 1 second
    if ((nanos_since_boot() - event.getLogMonoTime() < 1e9) && !fake_send) {
      panda->can_send(event.getSendcan());
    } else {
      LOGE("sendcan too old to send: %" PRIu64 ", %" PRIu64, nanos_since_boot(), event.getLogMonoTime());
    }
  }
}

void can_recv(Panda *panda, PubMaster *pm) {
  static std::vector<can_frame> raw_can_data;
  {
    raw_can_data.clear();
    bool valid = panda->can_receive(raw_can_data);

    MessageBuilder msg;
    auto evt = msg.initEvent();
    evt.setValid(valid);
    auto canData = evt.initCan(raw_can_data.size());
    for (size_t i = 0; i < raw_can_data.size(); ++i) {
      canData[i].setAddress(raw_can_data[i].address);
      canData[i].setDat(kj::arrayPtr((uint8_t*)raw_can_data[i].dat.data(), raw_can_data[i].dat.size()));
      canData[i].setSrc(raw_can_data[i].src);
    }
    pm->send("can", msg);
  }
}

void fill_panda_state(cereal::PandaState::Builder &ps, cereal::PandaState::PandaType hw_type, const health_t &health) {
  ps.setVoltage(health.voltage_pkt);
  ps.setCurrent(health.current_pkt);
  ps.setUptime(health.uptime_pkt);
  ps.setSafetyTxBlocked(health.safety_tx_blocked_pkt);
  ps.setSafetyRxInvalid(health.safety_rx_invalid_pkt);
  ps.setIgnitionLine((health.flags_pkt & HEALTH_FLAG_IGNITION_LINE) != 0U);
  ps.setIgnitionCan((health.flags_pkt & HEALTH_FLAG_IGNITION_CAN) != 0U);
  ps.setControlsAllowed((health.flags_pkt & HEALTH_FLAG_CONTROLS_ALLOWED) != 0U);
  ps.setTxBufferOverflow(health.tx_buffer_overflow_pkt);
  ps.setRxBufferOverflow(health.rx_buffer_overflow_pkt);
  ps.setPandaType(hw_type);
  ps.setSafetyModel(cereal::CarParams::SafetyModel(health.safety_mode_pkt));
  ps.setSafetyParam(health.safety_param_pkt);
  ps.setFaultStatus(cereal::PandaState::FaultStatus(health.fault_status_pkt));
  ps.setPowerSaveEnabled((health.flags_pkt & HEALTH_FLAG_POWER_SAVE_ENABLED) != 0U);
  ps.setHeartbeatLost((health.flags_pkt & HEALTH_FLAG_HEARTBEAT_LOST) != 0U);
  ps.setAlternativeExperience(health.alternative_experience_pkt);
  ps.setHarnessStatus(cereal::PandaState::HarnessStatus(health.car_harness_status_pkt));
  ps.setInterruptLoad(health.interrupt_load_pkt / 255.0f);
  ps.setFanPower(health.fan_power);
  ps.setSafetyRxChecksInvalid((health.flags_pkt & HEALTH_FLAG_SAFETY_RX_CHECKS_INVALID) != 0U);
  ps.setNmiReset((health.flags_pkt & HEALTH_FLAG_NMI_RESET) != 0U);
  ps.setHardfaultReset((health.flags_pkt & HEALTH_FLAG_HARDFAULT_RESET) != 0U);
  ps.setSpiErrorCount(health.spi_error_count_pkt);
  ps.setSbu1Voltage(health.sbu1_voltage_mV / 1000.0f);
  ps.setSbu2Voltage(health.sbu2_voltage_mV / 1000.0f);
  ps.setSoundOutputLevel(health.sound_output_level_pkt);
}

void fill_panda_can_state(cereal::PandaState::PandaCanState::Builder &cs, const can_health_t &can_health) {
  cs.setBusOff((bool)can_health.bus_off);
  cs.setBusOffCnt(can_health.bus_off_cnt);
  cs.setErrorWarning((bool)can_health.error_warning);
  cs.setErrorPassive((bool)can_health.error_passive);
  cs.setLastError(cereal::PandaState::PandaCanState::LecErrorCode(can_health.last_error));
  cs.setLastStoredError(cereal::PandaState::PandaCanState::LecErrorCode(can_health.last_stored_error));
  cs.setLastDataError(cereal::PandaState::PandaCanState::LecErrorCode(can_health.last_data_error));
  cs.setLastDataStoredError(cereal::PandaState::PandaCanState::LecErrorCode(can_health.last_data_stored_error));
  cs.setReceiveErrorCnt(can_health.receive_error_cnt);
  cs.setTransmitErrorCnt(can_health.transmit_error_cnt);
  cs.setTotalErrorCnt(can_health.total_error_cnt);
  cs.setTotalTxLostCnt(can_health.total_tx_lost_cnt);
  cs.setTotalRxLostCnt(can_health.total_rx_lost_cnt);
  cs.setTotalTxCnt(can_health.total_tx_cnt);
  cs.setTotalRxCnt(can_health.total_rx_cnt);
  cs.setTotalFwdCnt(can_health.total_fwd_cnt);
  cs.setCanSpeed(can_health.can_speed);
  cs.setCanDataSpeed(can_health.can_data_speed);
  cs.setCanfdEnabled(can_health.canfd_enabled);
  cs.setBrsEnabled(can_health.brs_enabled);
  cs.setCanfdNonIso(can_health.canfd_non_iso);
  cs.setIrq0CallRate(can_health.irq0_call_rate);
  cs.setIrq1CallRate(can_health.irq1_call_rate);
  cs.setIrq2CallRate(can_health.irq2_call_rate);
  cs.setCanCoreResetCnt(can_health.can_core_reset_cnt);
}

std::optional<bool> send_panda_states(PubMaster *pm, Panda *panda, bool is_onroad, bool spoofing_started) {
  // build msg
  MessageBuilder msg;
  auto evt = msg.initEvent();
  auto pss = evt.initPandaStates(1);

  auto health_opt = panda->get_state();
  if (!health_opt) {
    return std::nullopt;
  }

  health_t health = *health_opt;

  std::array<can_health_t, PANDA_CAN_CNT> can_health{};
  for (uint32_t i = 0; i < PANDA_CAN_CNT; i++) {
    auto can_health_opt = panda->get_can_state(i);
    if (!can_health_opt) {
      return std::nullopt;
    }
    can_health[i] = *can_health_opt;
  }

  if (spoofing_started) {
    health.flags_pkt |= HEALTH_FLAG_IGNITION_LINE;
  }

  bool ignition_local = (health.flags_pkt & (HEALTH_FLAG_IGNITION_LINE | HEALTH_FLAG_IGNITION_CAN)) != 0U;

  // Make sure CAN buses are live: safety_setter_thread does not work if Panda CAN are silent and there is only one other CAN node
  if (health.safety_mode_pkt == (uint8_t)(cereal::CarParams::SafetyModel::SILENT)) {
    panda->set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT);
  }

  bool power_save_desired = !ignition_local;
  if (((health.flags_pkt & HEALTH_FLAG_POWER_SAVE_ENABLED) != 0U) != power_save_desired) {
    panda->set_power_saving(power_save_desired);
  }

  // set safety mode to NO_OUTPUT when car is off or we're not onroad. ELM327 is an alternative if we want to leverage athenad/connect
  bool should_close_relay = !ignition_local || !is_onroad;
  if (should_close_relay && (health.safety_mode_pkt != (uint8_t)(cereal::CarParams::SafetyModel::NO_OUTPUT))) {
    panda->set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT);
  }

  auto ps = pss[0];
  fill_panda_state(ps, panda->hw_type, health);

  auto cs = std::array{ps.initCanState0(), ps.initCanState1(), ps.initCanState2()};
  for (uint32_t j = 0; j < PANDA_CAN_CNT; j++) {
    fill_panda_can_state(cs[j], can_health[j]);
  }

  // Convert faults bitset to capnp list
  // bits above the last fault type would leave unset entries, which read as relayMalfunction
  std::bitset<sizeof(health.faults_pkt) * 8> fault_bits(health.faults_pkt & ((2U << size_t(cereal::PandaState::FaultType::SAFETY_REDUNDANCY)) - 1U));
  auto faults = ps.initFaults(fault_bits.count());

  size_t j = 0;
  for (size_t f = size_t(cereal::PandaState::FaultType::RELAY_MALFUNCTION);
       f <= size_t(cereal::PandaState::FaultType::SAFETY_REDUNDANCY); f++) {
    if (fault_bits.test(f)) {
      faults.set(j, cereal::PandaState::FaultType(f));
      j++;
    }
  }

  pm->send("pandaStates", msg);
  return ignition_local;
}

void send_peripheral_state(Panda *panda, PubMaster *pm) {
  auto health_opt = panda->get_state();
  if (!health_opt) {
    return;
  }

  // build msg
  MessageBuilder msg;
  auto evt = msg.initEvent();

  auto ps = evt.initPeripheralState();
  ps.setPandaType(panda->hw_type);

  health_t health = *health_opt;
  ps.setVoltage(health.voltage_pkt);
  ps.setCurrent(health.current_pkt);

  uint16_t fan_speed_rpm = panda->get_fan_speed();
  ps.setFanSpeedRpm(fan_speed_rpm);

  pm->send("peripheralState", msg);
}

void process_panda_state(Panda *panda, PubMaster *pm, bool engaged, bool is_onroad, bool spoofing_started) {
  auto ignition_opt = send_panda_states(pm, panda, is_onroad, spoofing_started);
  if (!ignition_opt) {
    LOGE("Failed to get ignition_opt");
    return;
  }

  panda->send_heartbeat(engaged);
}

// Silver-core CFS background params cache so the 100 Hz Core 4 FF 55 pandad loop never blocks on ext4/UFS.
struct PandadParamsCache {
  std::atomic<bool> stop{false};
  std::atomic<bool> is_driver_view{false};
  std::atomic<bool> disable_driver_camera_ir{false};
  std::atomic<int> max_ir_pct{100};
  std::atomic<bool> not_car{false};
  std::atomic<bool> not_car_checked{false};
  std::atomic<bool> is_onroad{false};
  std::thread worker;

  void start() {
    worker = std::thread([this]() {
      struct sched_param sp = {};
      sched_setscheduler(0, SCHED_OTHER, &sp);
      if (sysconf(_SC_NPROCESSORS_CONF) >= 4) {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(2, &set);
        CPU_SET(3, &set);
        sched_setaffinity(0, sizeof(set), &set);
      }
      Params params;
      while (!stop.load(std::memory_order_acquire) && !do_exit) {
        is_driver_view.store(params.getBool("IsDriverViewEnabled"), std::memory_order_relaxed);
        disable_driver_camera_ir.store(params.getBool("DisableDriverCameraIR"), std::memory_order_relaxed);
        std::string max_s = params.get("DriverCameraIrMaxPercent");
        int pct = 100;
        if (!max_s.empty()) {
          try {
            pct = std::clamp(std::stoi(max_s), 0, 100);
          } catch (...) {
            pct = 100;
          }
        }
        max_ir_pct.store(pct, std::memory_order_relaxed);
        if (!not_car_checked.load(std::memory_order_relaxed) && is_onroad.load(std::memory_order_relaxed)) {
          std::string cp_bytes = params.get("CarParams");
          if (!cp_bytes.empty()) {
            AlignedBuffer aligned_buf;
            capnp::FlatArrayMessageReader cmsg(aligned_buf.align(cp_bytes.data(), cp_bytes.size()));
            cereal::CarParams::Reader CP = cmsg.getRoot<cereal::CarParams>();
            not_car.store(CP.getNotCar(), std::memory_order_relaxed);
            not_car_checked.store(true, std::memory_order_relaxed);
          }
        }
        util::sleep_for(250);
      }
    });
  }

  void join() {
    stop.store(true, std::memory_order_release);
    if (worker.joinable()) worker.join();
  }
};

void process_peripheral_state(Panda *panda, PubMaster *pm, bool no_fan_control, bool is_onroad, PandadParamsCache &params_cache) {
  static SubMaster sm({"deviceState", "cabinCameraState"});

  static uint64_t last_cabin_camera_t = 0;
  static uint16_t prev_fan_speed = 999;
  static int ir_pwr = 0;
  static int prev_ir_pwr = 999;
  static int max_ir_pct = 100;
  static uint32_t prev_frame_id = UINT32_MAX;
  static bool driver_view = false;

  // TODO: can we merge these?
  static FirstOrderFilter integ_lines_filter(0, 30.0, 0.05);
  static FirstOrderFilter integ_lines_filter_driver_view(0, 5.0, 0.05);

  {
    sm.update(0);
    if (sm.updated("deviceState") && !no_fan_control) {
      // Fan speed
      uint16_t fan_speed = sm["deviceState"].getDeviceState().getFanSpeedPercentDesired();
      if (fan_speed != prev_fan_speed || sm.frame % 100 == 0) {
        panda->set_fan_speed(fan_speed);
        prev_fan_speed = fan_speed;
      }
    }

    if (sm.updated("cabinCameraState")) {
      auto event = sm["cabinCameraState"];
      int cur_integ_lines = event.getCabinCameraState().getIntegLines();

      // reset the filter when camerad restarts
      if (event.getCabinCameraState().getFrameId() < prev_frame_id) {
        integ_lines_filter.reset(0);
        integ_lines_filter_driver_view.reset(0);
        driver_view = params_cache.is_driver_view.load(std::memory_order_relaxed);
      }
      prev_frame_id = event.getCabinCameraState().getFrameId();

      cur_integ_lines = (driver_view ? integ_lines_filter_driver_view : integ_lines_filter).update(cur_integ_lines);
      last_cabin_camera_t = event.getLogMonoTime();

      if (cur_integ_lines <= CUTOFF_IL) {
        ir_pwr = 0;
      } else if (cur_integ_lines > SATURATE_IL) {
        ir_pwr = 100;
      } else {
        ir_pwr = 100 * (cur_integ_lines - CUTOFF_IL) / (SATURATE_IL - CUTOFF_IL);
      }
    }

    // Disable IR on input timeout or when requested offroad.
    if (nanos_since_boot() - last_cabin_camera_t > 1e9 || (!is_onroad && params_cache.disable_driver_camera_ir.load(std::memory_order_relaxed))) {
      ir_pwr = 0;
    }

    // turn off IR leds if body
    params_cache.is_onroad.store(is_onroad, std::memory_order_relaxed);
    if (params_cache.not_car.load(std::memory_order_relaxed)) {
      ir_pwr = 0;
    }

    max_ir_pct = params_cache.max_ir_pct.load(std::memory_order_relaxed);
    ir_pwr = std::min(ir_pwr, max_ir_pct);

    if (ir_pwr != prev_ir_pwr || sm.frame % 100 == 0) {
      int16_t ir_panda = util::map_val(ir_pwr, 0, 100, 0, MAX_IR_PANDA_VAL);
      panda->set_ir_pwr(ir_panda);
      Hardware::set_ir_power(ir_pwr);
      prev_ir_pwr = ir_pwr;
    }
  }
}

struct FsyncPhasePll {
  std::array<double, 9> err_win{};
  size_t count = 0;
  size_t idx = 0;

  void reset() { count = 0; idx = 0; }

  uint16_t step(double age_s, double target_lead_s, double period_s) {
    // Signed phase error in [-period_s/2, +period_s/2]; 9-frame median (0.45 s) rejects
    // 4 Hz dm_fused GPU spikes (at most 2 of 9 frames) and normal +-1.5 ms modelExec jitter.
    const double err_s = std::remainder(age_s - target_lead_s, period_s);
    err_win[idx] = err_s;
    idx = (idx + 1U) % err_win.size();
    if (count < err_win.size()) {
      count++;
      if (count < err_win.size()) return 500U;
    }
    auto sorted = err_win;
    std::sort(sorted.begin(), sorted.end());
    const double med_err_s = sorted[4];
    double delay_s = (med_err_s >= 0.0) ? med_err_s : (med_err_s + period_s);
    // Wide late deadband (-2.5 ms) prevents one-sided delay-only wrap-around cycle slips
    // when real modelExec fluctuates +-1.5..2.0 ms; early deadband (+0.6 ms) holds 50.0 ms.
    constexpr double kEarlyDeadbandS = 0.0006;
    constexpr double kLateDeadbandS = 0.0025;
    if (delay_s <= kEarlyDeadbandS || delay_s >= (period_s - kLateDeadbandS)) {
      return 500U;
    }
    // Gentle overdamped gain (0.08 ms per 1.0 ms error, max +0.4 ms/frame) for zero overshoot.
    const long extra = std::clamp(std::lround((delay_s * 1000.0) * 0.8), 1L, 4L);
    return static_cast<uint16_t>(500L + extra);
  }
};

void pandad_run(Panda *panda) {
  const bool no_fan_control = getenv("NO_FAN_CONTROL") != nullptr;
  const bool spoofing_started = getenv("STARTED") != nullptr;
  const bool fake_send = getenv("FAKESEND") != nullptr;
  const bool fsync_pll_env = (getenv("NIXPILOT_PANDA_FSYNC_PLL") != nullptr &&
                              std::string(getenv("NIXPILOT_PANDA_FSYNC_PLL")) == "1");
  const double fsync_lead_s = getenv("NIXPILOT_PANDA_FSYNC_PLL_LEAD_MS")
    ? std::clamp(atof(getenv("NIXPILOT_PANDA_FSYNC_PLL_LEAD_MS")), 0.5, 4.0) * 1e-3 : 0.0025;
  const double fsync_period_s = getenv("NIXPILOT_PANDA_FSYNC_PLL_PERIOD_MS")
    ? std::clamp(atof(getenv("NIXPILOT_PANDA_FSYNC_PLL_PERIOD_MS")), 5.0, 20.0) * 1e-3 : 0.01;

  // Start helper thread for event-driven sendcan.
  std::thread send_thread(can_send_thread, panda, fake_send);
  PandadParamsCache params_cache;
  params_cache.start();

  RateKeeper rk("pandad", 100);
  SubMaster sm({"selfdriveState", "deviceState"});
  SubMaster model_sm({"modelV2"});
  PubMaster pm({"can", "pandaStates", "peripheralState"});
  PandaSafety panda_safety(panda);
  bool engaged = false;
  bool is_onroad = false;
  bool pinned_core4 = false;
  auto pin_pandad_core = [&](int core) -> bool {
    if (util::set_core_affinity({core}) != 0) {
      return false;
    }
#ifdef __linux__
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(core, &set);
    pthread_setaffinity_np(send_thread.native_handle(), sizeof(set), &set);
#endif
    return true;
  };
  constexpr double kModelTargetOffsetS = 0.0015;  // fire ~1.5 ms after modelV2 so plannerd finishes longitudinalPlan
  constexpr double kCtrlPeriodS = 0.01;
  bool fsync_pll_supported = false;
  uint16_t last_fsync_tenths = 500U;
  double last_model_rx_s = 0.0;
  FsyncPhasePll fsync_pll;
  if (fsync_pll_env) {
    if (panda->set_clock_source_period_tenths_ms(500U)) {
      fsync_pll_supported = true;
      LOGW("pandad: hardware TIM1/TIM8 FSYNC PLL enabled (lead=%.1f ms, period=%.1f ms)",
           fsync_lead_s * 1e3, fsync_period_s * 1e3);
    } else {
      LOGW("pandad: 0xe9 FSYNC period control unsupported by panda FW; falling back to soft PLL");
    }
  }

  // Main loop: receive CAN first, then process lower priority panda and peripheral state.
  while (!do_exit) {
    // Poll CAN at 100 Hz onroad, 20 Hz offroad (still 50 ms CAN ignition wake latency)
    if (is_onroad || rk.frame() % 5 == 0) {
      can_recv(panda, &pm);
    }

    // Hardware TIM1/TIM8 FSYNC PLL (when enabled & supported) or soft-PLL 100 Hz phase alignment.
    if (is_onroad) {
      model_sm.update(0);
      if (model_sm.updated("modelV2")) {
        const double now_s = seconds_since_boot();
        last_model_rx_s = now_s;
        const double model_s = model_sm["modelV2"].getLogMonoTime() * 1e-9;
        const double age_s = now_s - model_s;
        if (age_s >= 0.0 && age_s < 0.05) {
          if (fsync_pll_supported) {
            const uint16_t target_tenths = fsync_pll.step(age_s, fsync_lead_s, fsync_period_s);
            if (target_tenths != last_fsync_tenths) {
              if (panda->set_clock_source_period_tenths_ms(target_tenths)) {
                last_fsync_tenths = target_tenths;
              } else {
                LOGW("pandad: 0xe9 FSYNC period write failed; falling back to soft PLL");
                fsync_pll_supported = false;
              }
            }
          } else {
            const double phase_err = std::remainder(age_s - kModelTargetOffsetS, kCtrlPeriodS);
            rk.nudgePhase(-phase_err);
          }
        }
      } else if (fsync_pll_supported && (seconds_since_boot() - last_model_rx_s) > 0.5) {
        fsync_pll.reset();
        if (last_fsync_tenths != 500U && panda->set_clock_source_period_tenths_ms(500U)) {
          last_fsync_tenths = 500U;
        }
      }
    } else if (fsync_pll_supported) {
      fsync_pll.reset();
      if (last_fsync_tenths != 500U && panda->set_clock_source_period_tenths_ms(500U)) {
        last_fsync_tenths = 500U;
      }
    }

    // Process peripheral state at 20 Hz
    if (rk.frame() % 5 == 0) {
      process_peripheral_state(panda, &pm, no_fan_control, is_onroad, params_cache);
    }

    // Process panda state at 10 Hz
    if (rk.frame() % 10 == 0) {
      sm.update(0);
      engaged = sm.allAliveAndValid({"selfdriveState"}) && sm["selfdriveState"].getSelfdriveState().getEnabled();
      if (sm.updated("deviceState")) {
        is_onroad = sm["deviceState"].getDeviceState().getStarted();
      }
      if (!Hardware::PC()) {
        if (is_onroad && !pinned_core4) {
          pinned_core4 = pin_pandad_core(4);
        } else if (!is_onroad && pinned_core4) {
          pin_pandad_core(3);
          pinned_core4 = false;
        }
      }
      process_panda_state(panda, &pm, engaged, is_onroad, spoofing_started);
      panda_safety.configureSafetyMode(is_onroad);
    }

    // Send out peripheralState at 2Hz
    if (rk.frame() % 50 == 0) {
      send_peripheral_state(panda, &pm);
    }

    // Forward logs from panda to cloudlog at 10 Hz (debug printfs only; avoids 100 Hz SPI overhead)
    if (rk.frame() % 10 == 0) {
      std::string log = panda->serial_read();
      if (!log.empty()) {
        if (log.find("Register 0x") != std::string::npos) {
          // Log register divergent faults as errors
          LOGE("%s", log.c_str());
        } else {
          LOGD("%s", log.c_str());
        }
      }
    }

    rk.keepTime();
  }

  // Restore nominal 50.0 ms (20.000 Hz) FSYNC period on exit
  if (fsync_pll_supported && last_fsync_tenths != 500U) {
    panda->set_clock_source_period_tenths_ms(500U);
  }

  // Close relay on exit to prevent a fault
  if (is_onroad && !engaged) {
    panda->set_safety_model(cereal::CarParams::SafetyModel::NO_OUTPUT);
  }

  params_cache.join();
  send_thread.join();
}

void pandad_main_thread(std::string serial) {
  if (serial.empty()) {
    auto serials = Panda::list();

    if (serials.empty()) {
      LOGW("no pandas found, exiting");
      return;
    }
    serial = serials[0];
  }

  LOGW("connecting to panda: %s", serial.c_str());

  Panda *panda = nullptr;
  while (!do_exit) {
    panda = connect(serial);
    if (panda) break;
    util::sleep_for(100);
  }

  if (!do_exit) {
    LOGW("connected to panda");
    pandad_run(panda);
  }

  delete panda;
}
