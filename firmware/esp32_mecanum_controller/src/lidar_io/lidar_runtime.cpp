#ifdef ARDUINO
#include "lidar_io/lidar_runtime.h"
#include "usb_link/lidar_endpoint.h"
#include <esp_system.h>
#include <driver/pcnt.h>
#include <cstring>
#include <hal/gpio_ll.h>
#include <soc/gpio_struct.h>
#include <soc/gpio_sig_map.h>
#include <esp32s3/rom/gpio.h>

LidarRuntime* LidarRuntime::instance_ = nullptr;

void LidarChannels::begin() {
    commands_ = xQueueCreateStatic(16, sizeof(SourcedCommand), command_bytes_, &command_info_);
    replies_ = xQueueCreateStatic(16, sizeof(LidarReply), reply_bytes_, &reply_info_);
    status_ = xQueueCreateStatic(1, sizeof(LidarStatus), status_bytes_, &status_info_);
    frames_ = xQueueCreateStatic(1, sizeof(LidarFrame), frame_bytes_, &frame_info_);
}
bool LidarChannels::command(const bench::Command& command, lidar::ControlSource source,
                            uint64_t request_id, uint32_t expected_generation,
                            uint32_t transport_epoch, uint32_t drive_session) {
    if (command.type == bench::CommandType::Stop) {
        portENTER_CRITICAL(&stop_mux_);
        stop_request_id_ = request_id;
        stop_expected_generation_ = expected_generation;
        stop_transport_epoch_ = transport_epoch;
        stop_drive_session_ = drive_session;
        stop_source_.store(static_cast<uint8_t>(source));
        stop_.store(true, std::memory_order_release);
        portEXIT_CRITICAL(&stop_mux_);
        return true;
    }
    const SourcedCommand sourced{command, source, request_id, expected_generation,
                                 transport_epoch, drive_session};
    return xQueueSend(commands_, &sourced, 0) == pdTRUE;
}

LidarStopRequest LidarChannels::take_stop_request() {
    LidarStopRequest request;
    portENTER_CRITICAL(&stop_mux_);
    request.requested = stop_.exchange(false, std::memory_order_acq_rel);
    request.source = static_cast<lidar::ControlSource>(stop_source_.load());
    request.request_id = stop_request_id_;
    request.expected_generation = stop_expected_generation_;
    request.transport_epoch = stop_transport_epoch_;
    request.drive_session = stop_drive_session_;
    portEXIT_CRITICAL(&stop_mux_);
    return request;
}

void LidarRuntime::begin(bool diagnostic) {
    instance_ = this;
    diagnostic_ = diagnostic;
    control_source_ = lidar::ControlSource::None;
    status_.boot_id = esp_random();
    uart_.setRxBufferSize(2048);
    uart_.begin(orc_profile::kLidarBaud, SERIAL_8N1, orc_profile::kLidarRxPin, -1);
    gpio_ll_input_enable(&GPIO, static_cast<gpio_num_t>(orc_profile::kLidarRxPin));
    decoder_.setSerialReadCallback(read_byte);
    decoder_.setSerialWriteCallback(write_bytes);
    decoder_.setMotorPinCallback(motor);
    decoder_.setPacketCallback(packet);
    decoder_.setScanPointCallback(point);
    decoder_.setErrorCallback(error);
    decoder_.init();
    packet_diagnostics_.reset_sequence();
    decoder_.setScanTargetFreqHz(status_.target);
    counter_ready_ = pwm_.ready() && setup_counter();
    stop_epoch_ = pwm_.stop_epoch();
    publish_status();
}

int LidarRuntime::read_byte() {
    auto& self = *instance_;
    if (self.read_budget_ == 0 || !self.uart_.available()) return -1;
    --self.read_budget_;
    const int byte = self.uart_.read();
    if (byte >= 0) ++self.status_.rx_bytes;
    return byte;
}
void LidarRuntime::motor(float value, LDS::lds_pin_t pin) {
    if (pin != LDS::LDS_MOTOR_PWM_PIN) return;
    auto& self = *instance_;
    if (value == LDS::DIR_OUTPUT_PWM || value == LDS::DIR_OUTPUT_CONST || value == LDS::VALUE_LOW) {
        self.pwm_.lidar_duty(0);
        return;
    }
    if (value == LDS::VALUE_HIGH) value = 1;
    if (value < 0 || !std::isfinite(value)) {
        self.policy_.stop("invalid_motor_request");
        value = 0;
    }
    value = lidar::settled_duty(value, self.policy_.rotating(),
                                orc_profile::kLidarFixedRunningDuty);
    value = lidar::limited_duty(value, orc_profile::kLidarSpeedDutyCeiling);
    self.pwm_.lidar_duty(lidar::commanded_duty(
        value, orc_profile::kMeasuredLidarMaxDuty,
        orc_profile::kLidarMotorBenchOverride,
        orc_profile::kLidarFixedFullDuty, self.policy_.active()));
}
void LidarRuntime::packet(uint8_t* data, uint16_t length, bool) {
    auto& self = *instance_;
    ++self.status_.valid_packets;
    const bool measurement_valid =
        self.packet_diagnostics_.observe_checksum_valid(data, length);
    const bool speed_valid = lidar::packet_has_positive_scan_speed(data, length);
    self.packet_gate_.begin_packet(measurement_valid);
    self.status_.packet_invalid_data_readings = self.packet_diagnostics_.invalid_data_readings;
    self.status_.packet_strength_warnings = self.packet_diagnostics_.strength_warnings;
    self.status_.packet_zero_distances = self.packet_diagnostics_.zero_distances;
    self.status_.packet_usable_readings = self.packet_diagnostics_.usable_readings;
    self.status_.index_transitions = self.packet_diagnostics_.index_transitions;
    self.status_.index_invalid = self.packet_diagnostics_.invalid_indices;
    self.status_.index_duplicates = self.packet_diagnostics_.duplicate_indices;
    self.status_.index_backwards = self.packet_diagnostics_.backward_indices;
    self.status_.zero_speed_packets = self.packet_diagnostics_.zero_speed_packets;
    if (!measurement_valid || !speed_valid) return;

    ++self.status_.measurement_packets;
    self.status_.last_measurement_us = micros();
    const uint16_t speed_raw = lidar::packet_scan_speed_raw(data, length);
    self.accepted_scan_hz_ = static_cast<float>(speed_raw) / 64.0f / 60.0f;
    self.status_.hz = self.accepted_scan_hz_;
    self.policy_.packet(millis(), self.accepted_scan_hz_);
    // A PID saturated at the startup ceiling never calls motor() again, so
    // switch to the fixed running duty here once rotation is proven.
    if (lidar::fixed_running_duty_valid(orc_profile::kLidarFixedRunningDuty) &&
        self.policy_.rotating()) {
        const float duty = lidar::commanded_duty(
            orc_profile::kLidarFixedRunningDuty, orc_profile::kMeasuredLidarMaxDuty,
            orc_profile::kLidarMotorBenchOverride, orc_profile::kLidarFixedFullDuty, true);
        const float maximum = lidar::effective_max_duty(
            orc_profile::kMeasuredLidarMaxDuty, orc_profile::kLidarMotorBenchOverride);
        if (self.pwm_.lidar_raw() != lidar::raw_duty(duty, maximum))
            self.pwm_.lidar_duty(duty);
    }
    if (self.status_.streaming && self.policy_.active())
        self.scan_.packet(data[1] - 0xa0, micros());
}
void LidarRuntime::point(float angle, float distance, float quality, bool) {
    auto& self = *instance_;
    if (self.packet_gate_.allow_points() && self.status_.streaming && self.policy_.active())
        self.scan_.point(angle, distance, quality);
}
void LidarRuntime::error(LDS::result_t code, String) {
    if (code == LDS::ERROR_CHECKSUM) {
        ++instance_->status_.checksum_errors;
        instance_->scan_.checksumError();
    }
}

bool LidarRuntime::start(lidar::ControlSource source) {
    if (!lidar::start_permitted(policy_.active(), control_source_, source))
        return false;
    if (policy_.active()) return true;
    if (!policy_.start(millis(), healthy_ && pwm_.ready() && counter_ready_, diagnostic_,
                       lidar::heartbeat_timeout_ms(source), lidar::heartbeat_reason(source)))
        return false;
    decoder_.init();
    packet_diagnostics_.reset_sequence();
    scan_.reset();
    packet_gate_.begin_packet(false);
    accepted_scan_hz_ = 0.0f;
    status_.hz = 0.0f;
    const float max_motor_duty = lidar::limited_duty(
        orc_profile::kLidarSpeedDutyCeiling, lidar::effective_max_duty(
            orc_profile::kMeasuredLidarMaxDuty, orc_profile::kLidarMotorBenchOverride));
    // Use the same ceiling inside PID and hardware; ramp can break static friction.
    if (decoder_.setMotorDutyLimit(max_motor_duty) != LDS::RESULT_OK ||
        decoder_.setMotorStartupDuty(orc_profile::kLidarStartupDuty) != LDS::RESULT_OK ||
        decoder_.setMotorStartupRamp(orc_profile::kLidarStartupRampMs) != LDS::RESULT_OK) {
        emergency_stop("driver_start_failed");
        return false;
    }
    // External TB6612: zero PWMA before starting PID; no hub M4/I2C command.
    if (!pwm_.lidar_duty(0) ||
        decoder_.setScanTargetFreqHz(status_.target) != LDS::RESULT_OK ||
        decoder_.start() != LDS::RESULT_OK || !pwm_.ready()) {
        emergency_stop("driver_start_failed");
        return false;
    }
    control_source_ = source;
    control_epoch_ = 0;
    started_ = millis();
    status_.last_run_duty_raw = pwm_.lidar_raw();
    status_.last_run_pwm_hz = 0;
    stop_epoch_ = pwm_.stop_epoch();
    set_m4_on(true);
    return true;
}
void LidarRuntime::emergency_stop(const char* reason) {
    channels_.clear_commands();
    policy_.stop(reason);
    packet_diagnostics_.reset_sequence();
    packet_gate_.begin_packet(false);
    decoder_.stop();
    pwm_.emergency_stop();
    set_m4_on(false);
    control_source_ = lidar::ControlSource::None;
    control_epoch_ = 0;
    control_drive_session_ = 0;
    status_.streaming = false;
    status_.stream_target = lidar::ControlSource::None;
    stop_epoch_ = pwm_.stop_epoch();
    channels_.clear_frames();
    scan_.reset();
}
void LidarRuntime::execute(const bench::Command& command,
                           lidar::ControlSource source, bool allow_start,
                           uint64_t request_id, uint32_t expected_generation,
                           uint32_t transport_epoch, uint32_t drive_session) {
    lidar::refresh_heartbeat_if_owned(policy_, control_source_, source,
                                      millis());
    bool ok = true;
    const char* rejection_reason = nullptr;
    if (request_id) status_.request_id = request_id;
    switch (command.type) {
        case bench::CommandType::Start:
            if (request_id && expected_generation != status_.generation) {
                rejection_reason = "stale_generation";
                ok = false;
            } else if (request_id &&
                       (!std::isfinite(command.target_hz) ||
                        command.target_hz < bench::kMinTargetHz ||
                        command.target_hz > bench::kMaxTargetHz)) {
                rejection_reason = "invalid_command";
                ok = false;
            } else if (!lidar::start_permitted(policy_.active(), control_source_, source)) {
                rejection_reason = "owner_busy";
                ok = false;
            } else if (!allow_start) {
                rejection_reason = "owner_busy";
                ok = false;
            } else {
                if (request_id) {
                    if (decoder_.setScanTargetFreqHz(command.target_hz) != LDS::RESULT_OK) {
                        rejection_reason = "driver_start_failed";
                        ok = false;
                    } else {
                        status_.target = command.target_hz;
                    }
                }
                if (ok) {
                    ok = allow_start && start(source);
                    if (!ok) {
                        rejection_reason =
                            std::strcmp(policy_.reason(), "motor_power_unverified") == 0
                                ? "hardware_interlock" : policy_.reason();
                    } else if (request_id) {
                        control_epoch_ = source == lidar::ControlSource::Usb
                            ? transport_epoch : 0;
                        control_drive_session_ = source == lidar::ControlSource::Usb
                            ? drive_session : 0;
                        status_.streaming = true;
                        status_.stream_target = source;
                        scan_.reset();
                        channels_.clear_frames();
                    }
                }
            }
            break;
        case bench::CommandType::Stop: emergency_stop("host_stop"); break;
        case bench::CommandType::SetTarget:
            status_.target = command.target_hz;
            ok = decoder_.setScanTargetFreqHz(status_.target) == LDS::RESULT_OK;
            break;
        case bench::CommandType::StreamRos:
            status_.streaming = true;
            status_.stream_target = source;
            scan_.reset(); channels_.clear_frames(); break;
        case bench::CommandType::StreamOff:
            status_.streaming = false;
            status_.stream_target = lidar::ControlSource::None;
            emergency_stop("stream_off"); break;
        case bench::CommandType::Hello:
        case bench::CommandType::Status:
        case bench::CommandType::Ping: break;
        default: ok = false; break;  // No motor probe or unversioned stream.
    }
    publish_status();
    if (command.type != bench::CommandType::Ping) {
        LidarReply reply{};
        reply.type = command.type;
        reply.ok = ok;
        reply.request_id = request_id;
        reply.transport_epoch = transport_epoch;
        reply.drive_session = drive_session;
        reply.generation = status_.generation;
        reply.reason = ok ? "none" :
            rejection_reason ? rejection_reason : status_.reason;
        reply.status = status_;
        reply.source = source;
        channels_.reply(reply);
    }
}
void LidarRuntime::publish_status() {
    status_.active = policy_.active();
    status_.reason = policy_.reason();
    status_.hardware_ready = healthy_ && pwm_.ready() && counter_ready_;
    status_.pwm_ready = pwm_.ready() && counter_ready_;
    status_.pwm_fault = pwm_.fault() || !counter_ready_;
    status_.duty_raw = pwm_.lidar_raw();
    status_.hz = accepted_scan_hz_;
    status_.control_source = lidar::control_source_name(control_source_);
    status_.rx_gpio_level = gpio_ll_get_level(&GPIO, static_cast<gpio_num_t>(orc_profile::kLidarRxPin)) != 0;
    status_.sample_us = micros();
    status_.feedback_fresh = status_.measurement_packets != 0 &&
                             status_.sample_us - status_.last_measurement_us < 500000u;
    const bool changed = !status_published_ ||
        status_.active != published_status_.active ||
        status_.streaming != published_status_.streaming ||
        status_.stream_target != published_status_.stream_target ||
        std::strcmp(status_.control_source, published_status_.control_source) != 0 ||
        status_.hardware_ready != published_status_.hardware_ready ||
        status_.pwm_ready != published_status_.pwm_ready ||
        status_.pwm_fault != published_status_.pwm_fault ||
        std::strcmp(status_.reason, published_status_.reason) != 0;
    if (changed && status_published_) {
        ++status_.generation;
        if (!status_.generation) ++status_.generation;
    }
    published_status_ = status_;
    status_published_ = true;
    channels_.status(static_cast<const LidarStatus&>(status_));
}
void LidarRuntime::step(bool hardware_healthy, const OrcHardwareSample& sample,
                        bool auto_locked, bool usb_heartbeat_fresh,
                        bool usb_link_connected, uint32_t usb_link_epoch,
                        uint32_t usb_drive_session) {
    healthy_ = hardware_healthy;
    const bool hardware_stop = policy_.active() &&
        (!healthy_ || stop_epoch_ != pwm_.stop_epoch());
    const bool usb_owner_lost = policy_.active() &&
        control_source_ == lidar::ControlSource::Usb &&
        control_epoch_ &&
        !usb_link::lidar_request_session_current(
            control_epoch_, control_drive_session_, usb_link_connected,
            usb_link_epoch, usb_drive_session);

    const lidar::ToggleAction circle_action = circle_toggle_.update(
        sample.gamepad_live && sample.gamepad_connected,
        sample.gamepad.circle, policy_.active(), auto_locked);
    if (policy_.active() && control_source_ == lidar::ControlSource::Ps4 &&
        sample.gamepad_live) {
        // The PS4 packet freshness window is the lease; USB traffic cannot
        // keep a PS4-owned scan running.
        lidar::refresh_heartbeat_if_owned(policy_, control_source_,
                                          lidar::ControlSource::Ps4, millis());
    }
    if (policy_.active() && control_source_ == lidar::ControlSource::Usb &&
        usb_heartbeat_fresh) {
        policy_.heartbeat(millis());
    }

    bench::Command queued[16]{};
    lidar::ControlSource queued_source[16]{};
    uint64_t queued_request_id[16]{};
    uint32_t queued_expected_generation[16]{};
    uint32_t queued_transport_epoch[16]{};
    uint32_t queued_drive_session[16]{};
    unsigned queued_count = 0;
    LidarStopRequest stop_request = channels_.take_stop_request();
    bool usb_stop = stop_request.requested;
    SourcedCommand sourced;
    while (queued_count < 16 && channels_.receive(sourced)) {
        queued[queued_count] = sourced.command;
        queued_source[queued_count] = sourced.source;
        queued_request_id[queued_count] = sourced.request_id;
        queued_expected_generation[queued_count] = sourced.expected_generation;
        queued_transport_epoch[queued_count] = sourced.transport_epoch;
        queued_drive_session[queued_count] = sourced.drive_session;
        ++queued_count;
    }
    const LidarStopRequest late_initial_stop = channels_.take_stop_request();
    if (late_initial_stop.requested) stop_request = late_initial_stop;
    usb_stop = late_initial_stop.requested || usb_stop;
    const lidar::CycleDecision decision = lidar::arbitrate_cycle(
        policy_.active(), control_source_, sample.gamepad_live, circle_action,
        usb_stop, hardware_stop, queued, queued_count);

    bool stop_requested = decision.stop != lidar::StopRequest::None;
    if (stop_requested) {
        if (decision.suppress_queued_commands) channels_.clear_commands();
        if (decision.stop == lidar::StopRequest::Usb) {
            if (decision.command_index >= 0) {
                execute(queued[decision.command_index],
                        queued_source[decision.command_index], true,
                        queued_request_id[decision.command_index],
                        queued_expected_generation[decision.command_index],
                        queued_transport_epoch[decision.command_index],
                        queued_drive_session[decision.command_index]);
            } else {
                execute(bench::Command{bench::CommandType::Stop, 0},
                        stop_request.source, true, stop_request.request_id,
                        stop_request.expected_generation,
                        stop_request.transport_epoch, stop_request.drive_session);
            }
        } else if (decision.stop == lidar::StopRequest::StreamOff) {
            execute(queued[decision.command_index],
                    queued_source[decision.command_index], true,
                    queued_request_id[decision.command_index],
                    queued_expected_generation[decision.command_index],
                    queued_transport_epoch[decision.command_index],
                    queued_drive_session[decision.command_index]);
        } else if (decision.stop == lidar::StopRequest::HardwareInterlock) {
            emergency_stop("hardware_interlock");
        } else if (decision.stop == lidar::StopRequest::Ps4Disconnected) {
            emergency_stop("ps4_disconnected");
        } else if (decision.stop == lidar::StopRequest::Ps4ToggleOff) {
            emergency_stop("ps4_toggle_off");
        }
    } else if (usb_owner_lost) {
        channels_.clear_commands();
        emergency_stop("disconnected");
        stop_requested = true;
    } else {
        if (decision.start_from_ps4) {
            const LidarStopRequest late_stop = channels_.take_stop_request();
            if (late_stop.requested) {
                channels_.clear_commands();
                execute(bench::Command{bench::CommandType::Stop, 0},
                        late_stop.source, true, late_stop.request_id,
                        late_stop.expected_generation,
                        late_stop.transport_epoch, late_stop.drive_session);
                stop_requested = true;
            } else {
                // A simultaneous USB START cannot claim this run or change its
                // owner; the PS4 edge is handled first in the control task.
                execute(bench::Command{bench::CommandType::Start, 0},
                        lidar::ControlSource::Ps4);
            }
        }
        if (!stop_requested) {
            for (unsigned i = 0; i < queued_count; ++i) {
                const LidarStopRequest late_stop = channels_.take_stop_request();
                if (late_stop.requested) {
                    channels_.clear_commands();
                    execute(bench::Command{bench::CommandType::Stop, 0},
                            late_stop.source, true, late_stop.request_id,
                            late_stop.expected_generation,
                            late_stop.transport_epoch, late_stop.drive_session);
                    stop_requested = true;
                    break;
                }
                if (queued_source[i] == lidar::ControlSource::Usb &&
                    queued_transport_epoch[i] &&
                    (!usb_link_connected ||
                     queued_transport_epoch[i] != usb_link_epoch ||
                     (queued[i].type == bench::CommandType::Start &&
                      queued_request_id[i] &&
                      !usb_link::lidar_request_session_current(
                          queued_transport_epoch[i], queued_drive_session[i],
                          usb_link_connected, usb_link_epoch, usb_drive_session)))) {
                    if (queued_request_id[i]) {
                        LidarReply dropped{};
                        dropped.type = queued[i].type;
                        dropped.ok = false;
                        dropped.request_id = queued_request_id[i];
                        dropped.transport_epoch = queued_transport_epoch[i];
                        dropped.drive_session = queued_drive_session[i];
                        dropped.generation = status_.generation;
                        dropped.reason = "disconnected";
                        dropped.source = queued_source[i];
                        dropped.status = status_;
                        channels_.reply(dropped);
                    }
                    continue;
                }
                execute(queued[i], queued_source[i],
                        !decision.start_from_ps4, queued_request_id[i],
                        queued_expected_generation[i], queued_transport_epoch[i],
                        queued_drive_session[i]);
            }
        }
    }

    // Catch a STOP that arrived while this cycle was draining its snapshot of
    // USB commands, before any later START can persist into the next cycle.
    if (!stop_requested) {
        const LidarStopRequest final_stop = channels_.take_stop_request();
        if (final_stop.requested) {
            channels_.clear_commands();
            execute(bench::Command{bench::CommandType::Stop, 0},
                    final_stop.source, true, final_stop.request_id,
                    final_stop.expected_generation, final_stop.transport_epoch,
                    final_stop.drive_session);
        }
    }

    read_budget_ = 512;  // > 115200-baud input per 20 ms, bounded work per cycle.
    const bool was_active = policy_.active();
    decoder_.loop();
    update_counter();
    if (was_active && !policy_.active()) emergency_stop(policy_.reason());
    if (was_active) {
        status_.last_run_duty_raw = pwm_.lidar_raw();
        status_.last_run_pwm_hz = status_.pwm_hz;
    }
    const bool active_before_policy_check = policy_.active();
    policy_.check(millis(), healthy_ && pwm_.ready() && counter_ready_,
                  accepted_scan_hz_, status_.target);
    if (active_before_policy_check && !policy_.active())
        emergency_stop(policy_.reason());
    if (policy_.active() && millis() - started_ > 600) {
        const uint32_t now = millis();
        const uint32_t raw = pwm_.lidar_raw();
        uint32_t pending_age = partial_feedback_pending_ms_;
        if (lidar::pwm_output_mode(raw) == lidar::PwmOutputMode::Partial &&
            !pwm_frequency_valid_) {
            const uint32_t segment = now - pwm_mode_since_;
            pending_age = lidar::accumulate_unverified_partial_ms(pending_age, segment);
        }
        const bool waiting_for_partial_window = lidar::feedback_window_pending(
            raw, pwm_frequency_valid_, pending_age);
        const bool positive_high = gpio_ll_get_level(
            &GPIO, static_cast<gpio_num_t>(orc_profile::kLidarPwmPin)) != 0;
        if (!lidar::feedback_electrical_healthy(raw, positive_high) ||
            (!waiting_for_partial_window &&
             !lidar::feedback_healthy(raw, status_.pwm_hz, positive_high,
                                      pwm_frequency_valid_)))
            emergency_stop("pwm_feedback_fault");
    }
    if (scan_.ready() && policy_.active()) {
        const RosScan::Frame& frame = scan_.frame();
        if (frame.end_us != proximity_seq_) {
            // Keyed by revolution end time: the scan stays ready until consumed.
            proximity_seq_ = frame.end_us;
            static const proximity::Geometry geometry{
                orc_robot_config::lidar_offset_x, orc_robot_config::lidar_offset_y,
                orc_robot_config::footprint_half_length,
                orc_robot_config::footprint_half_width,
                orc_robot_config::lidar_offset_yaw};
            proximity::build(frame.ranges_mm, RosScan::kSlots, frame.end_us,
                             proximity_.seq + 1, geometry, proximity_);
        }
    }
    if (scan_.ready() && policy_.active() && status_.streaming) {
        pending_.scan = scan_.frame();
        pending_.scan.seq = next_sequence_++;
        pending_.boot_id = status_.boot_id;
        if (channels_.frame_pending()) ++status_.dropped;
        pending_.dropped = status_.dropped + scan_.droppedScans();
        ++status_.scans;
        channels_.frame(static_cast<const LidarFrame&>(pending_));
        scan_.consume();
    }
    publish_status();
}

bool LidarRuntime::setup_counter() {
    pcnt_config_t config{};
    config.pulse_gpio_num = PCNT_PIN_NOT_USED;
    config.ctrl_gpio_num = PCNT_PIN_NOT_USED;
    config.unit = PCNT_UNIT_0; config.channel = PCNT_CHANNEL_0;
    config.pos_mode = PCNT_COUNT_INC; config.neg_mode = PCNT_COUNT_DIS;
    config.lctrl_mode = PCNT_MODE_KEEP; config.hctrl_mode = PCNT_MODE_KEEP;
    config.counter_h_lim = 32767; config.counter_l_lim = -32768;
    if (pcnt_unit_config(&config) != ESP_OK) return false;
    // Preserve the PWM output route while enabling feedback from its pad.
    gpio_ll_input_enable(&GPIO, static_cast<gpio_num_t>(orc_profile::kLidarPwmPin));
    gpio_matrix_in(orc_profile::kLidarPwmPin, PCNT_SIG_CH0_IN0_IDX, false);
    counter_at_ = millis();
    pwm_mode_since_ = counter_at_;
    pwm_output_mode_ = lidar::pwm_output_mode(pwm_.lidar_raw());
    pwm_frequency_valid_ = false;
    return pcnt_counter_pause(PCNT_UNIT_0) == ESP_OK &&
           pcnt_counter_clear(PCNT_UNIT_0) == ESP_OK &&
           pcnt_counter_resume(PCNT_UNIT_0) == ESP_OK;
}
void LidarRuntime::update_counter() {
    const uint32_t now = millis();
    const auto mode = lidar::pwm_output_mode(pwm_.lidar_raw());
    if (!counter_ready_) return;
    if (mode != pwm_output_mode_) {
        if (pwm_output_mode_ == lidar::PwmOutputMode::Partial && !pwm_frequency_valid_) {
            const uint32_t segment = now - pwm_mode_since_;
            partial_feedback_pending_ms_ = lidar::accumulate_unverified_partial_ms(
                partial_feedback_pending_ms_, segment);
        }
        if (pcnt_counter_clear(PCNT_UNIT_0) != ESP_OK) { counter_ready_ = false; return; }
        pwm_output_mode_ = mode;
        pwm_mode_since_ = counter_at_ = now;
        pwm_frequency_valid_ = false;
        status_.pwm_hz = 0;
        return;
    }
    if (mode != lidar::PwmOutputMode::Partial) {
        if (now - pwm_mode_since_ >= 250) partial_feedback_pending_ms_ = 0;
        status_.pwm_hz = 0;
        return;
    }
    const uint32_t elapsed = now - counter_at_;
    if (elapsed < 250) return;
    int16_t edges = 0;
    if (pcnt_get_counter_value(PCNT_UNIT_0, &edges) != ESP_OK ||
        pcnt_counter_clear(PCNT_UNIT_0) != ESP_OK) { counter_ready_ = false; return; }
    pwm_frequency_valid_ = mode == lidar::PwmOutputMode::Partial &&
                           now - pwm_mode_since_ >= 250;
    status_.pwm_hz = pwm_frequency_valid_ ? edges * 1000.0f / elapsed : 0;
    if (pwm_frequency_valid_) partial_feedback_pending_ms_ = 0;
    counter_at_ = now;
}
#endif
