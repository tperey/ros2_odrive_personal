#include "FurataStateMachine.hpp"

#include <Arduino.h>
#include <math.h>
#include <string.h>
#include <algorithm>

#include <m8325s_furata/arm2.hpp>
#include <m8325s_furata/sm_config.hpp>
#include <m8325s_furata/lqr.hpp>
#include <m8325s_furata/cogging_config.hpp>

/*
 * TEMPLATE: every body below is a TODO. The stubs compile and return safe
 * defaults (tau = 0, no transitions) so you can fill in one piece at a time.
 * See the header for the call diagram and state table.
 */

static constexpr float kPi = 3.14159265358979f;

FurataStateMachine::FurataStateMachine(Encoder& enc, FurataKFBase& kf)
    : _enc(enc), _kf(kf) {
    // Nothing else: hardware isn't ready at static-init time. Do setup in begin().
}

/* ===================================================================== */
/*  PUBLIC                                                               */
/* ===================================================================== */

void FurataStateMachine::begin(const FrictionCompParams& fcp, const float* cogging_map, float anticog_percent_to_use) {
    // Start Odrive
    initialize_singleODCW(1, DEFAULT_BAUD, false, false);  // Odrive

    // FFwd
    load_anticogging_config(cogging_map, anticog_percent_to_use, 0.0, 0.0); // Ffwd
    load_friction_comp(fcp);

    // Seed
    _enc.write(0);  // Requires pendulum starts down
    _seedFilterFromMeasurements();

    // Initialize SM
    _state = State::BOOT;
    _entry(_state); // Since running SM does not handle initial transition
}

void FurataStateMachine::tick() {
    // TODO: the fixed skeleton. Same in every state.
    
    _events = 0;                               // events live for one tick
    _sense();
    _estimate();
    _checkEvents();
    std::optional<State> next = _handleEvents(_state);
    _transitionTo(next);
    float tau = _during(_state);  // returns tau for the (possibly new) state
    _actuate(tau);
    _sendTelemetry();
}

/* ===================================================================== */
/*  tick() STEPS                                                         */
/* ===================================================================== */

void FurataStateMachine::_sense() {

    // t1
    poll_telemetry();
    OdriveFeedback fb;
    convert_current_odrv0_feedback(fb);
    _t1Meas = fb.pos_rad;

    // t2
    _t2Meas = SMConfig::ENC_SIGN * _enc.read() * SMConfig::RAD_PER_PULSE; // Do not wrap, Kalman handles this
}

void FurataStateMachine::_estimate() {
    // Torque acting up to this tick was TAU PREV (pre-compensation)
    _kf.step(_tauPrev, _t1Meas, _t2Meas);
    _kf.getState(_x);
}

void FurataStateMachine::_checkEvents() {
    // TODO: turn the world into event bits. Post everything that's true right
    // now, regardless of state; _handleEvents decides what matters.
    _readSerialCommands();  // HOST_CONNECTED, HOST_DISCONNECTED

    // PEND_SETTLED (KF already updated this step)
    float t2_from_btm = _wrapPi(_x[1] - kPi);
    if ( fabsf(t2_from_btm) < SMConfig::START_MAX_T2
         && fabsf(_x[3]) < SMConfig::START_MAX_T2D ) {
        _post(Event::PEND_SETTLED);
        // TODO: Start TIMER instead, and/or check TRANSITION
    }

    // CAUGHT
    if ( fabsf(_x[1]) <= SMConfig::CATCH_ANGLE) {
        _post(Event::CAUGHT);
        // TODO: consider velocity
        // TODO: handle event flooding?
    }

    // FALLEN
    if ( fabsf(_x[1]) >= SMConfig::FALL_ANGLE) {
        _post(Event::FELL);
        // TODO: consider velocity
        // TODO: handle event flooding?
    }

    // BALANCE TIMEOUT
    if (_timeInStateMs() > SMConfig::TIMEOUT_TO_FALL_MS) {
        _post(Event::BALANCE_TIMEOUT);
    }

    // RESET TIMEOUT
    if (_timeInStateMs() > SMConfig::TIMEOUT_IN_RESET_MS) {
        _post(Event::RESET_TIMEOUT);
    }

    // Sources to cover (thresholds live in SMConfig):
    //   - ODrive health: the wrapper has a reader for axis error / heartbeat age
    //   - Estimate sanity: what happens to the filter if x_hat goes non-finite?
    //   - Arm range (t1)
    //   - Pendulum: catchable near upright (CAUGHT), fallen (FELL). Which x_hat entries?
    //   - Time in state (SWINGUP_TIMEOUT)
    //   - Serial link dropped (HOST_DISCONNECTED), if not covered by the reader
    //
    // _fault should record the FIRST reason you ended up in FAULT. Think about
    // where to set it so a later fault can't overwrite it.
}

std::optional<State> FurataStateMachine::_handleEvents(State s) {
    // TODO: implement the state table in the header. Each rule: "in state S, on
    // event E: (optionally) do something, then (optionally) go somewhere".
    //   - Check rules from most to least important (that ordering IS the priority).
    //   - A rule that changes state returns; the first one to fire wins.
    //   - An internal reaction (act, stay) does NOT return, so it can't block a
    //     lower-priority transition.
    //   - Return s if nothing changes state.
    //   - Effects run BEFORE exit(old). Anything that's true of the new state
    //     however you got there belongs in _entry instead.
    //
    // Questions to settle:
    //   - Which rules are global, and which states are they excluded from?
    //   - How do you leave FAULT? (still open)
    //   - Should T1_LIMIT fault when the motor isn't armed?
    //   - BOOT + HOST_CONNECTED: the ack is this rule's effect.
    //   - IDLE -> SWING_UP is automatic on PEND_SETTLED: after a FELL or a
    //     SWINGUP_TIMEOUT, that means an automatic retry once it settles. Intended?
    std::optional<State> next;

    // Global changes
    if (_has(Event::HOST_DISCONNECTED) && s != State::BOOT) {
        next = State::BOOT;
        return next; // No more event handling allowed
    }

    // By state changes
    switch (s) {
        case State::BOOT:
            if (_has(Event::HOST_CONNECTED)) {
                Serial.write(MY_HANDSHAKE); // Indicate connection to logger
                next = State::IDLE;
            }
            break;
        case State::IDLE:
            if (_has(Event::PEND_SETTLED)) {
                next = State::SWING_UP;
            }
            break;
        case State::SWING_UP:
            if (_has(Event::CAUGHT)) {
                next = State::BALANCE;
            }
            break;
        case State::BALANCE:
            if (_has(Event::FELL)) {
                next = State::IDLE;
            } else if (_has(Event::BALANCE_TIMEOUT)) {
                next = State::RESET;
            }
            break;
        case State::RESET:
            if (_has(Event::RESET_TIMEOUT)) {
                next = State::IDLE;
            }
            break;
        default:
            break;
    }

    return next;
}

void FurataStateMachine::_transitionTo(std::optional<State> next) {
    // Run the exit action of the old state, switch, run the entry action
    // of the new one.

    // Exit if no transition
    if (!next) {
        return;
    }

    _exit(_state);
    _state = *next;
    _entry(_state);
}

void FurataStateMachine::_entry(State s) {
    // TODO: once, on arrival. Record the entry time for _timeInStateMs().
    //
    // Per state, see the table in the header. Things to watch:
    //   - stop_motor_single() / start_motor_single() BLOCK ~150 ms and call
    //     clearErrors(). stop_motor_single() loops forever if the ODrive is dead.
    //     Which entries can't risk that? (FAULT; BOOT if it can follow a dropped link)
    //   - SWING_UP: the filter "missed" the blocking time. How do you recover?
    //     And when should the swing-up timer start?
    //   - BOOT can now be entered from an armed state, so its entry must disarm.

    switch (s) {
        case State::BOOT:
            stop_motor_single(); // TODO: confirm/test how to handle blocking here
            break;
        case State::IDLE:
            stop_motor_single(); // Can be redundant, but thats ok
            break;
        case State::SWING_UP:
            start_motor_single();
            // Recover filter after blocking code to start motor
            _seedFilterFromMeasurements();
            break;
        case State::BALANCE:
            _t1_center = _x[0];
            break;
        default:
            break;
    }

    // Anytime _entry is called, we've undergone a transition. So reset time
    _stateEntryMs = millis();
}

float FurataStateMachine::_during(State s) {
    // every tick while in s. Return the torque this state asks for.
    // NEVER change _state here. See the "during" column of the state table.
    float tau = 0.0f;
    switch (s) {
        case State::BALANCE:
            tau = _lqrTorque(_x);
            break;
        case State::SWING_UP:
            tau = _swingUpTorque(_x);
            break;
        case State::RESET:
            tau = SMConfig::RESET_TORQUE;
            break;
        default:
            break;
    }
    
    return tau;
}

void FurataStateMachine::_exit(State s) {
    // TODO: once, on leaving. Undo what entry set up. Likely mostly empty.
    // Is there any state whose bookkeeping (e.g. _fault) should be cleared on exit?
    switch (s) {
        // BOOT: nothing? TODO: confirm
        // IDLE: nothing? TODO: confirm
        default:
            break;
    }
}

void FurataStateMachine::_actuate(float tau) {
    // Limit tau (SMConfig), send it only if the state is armed, and record
    // what ACTUALLY acted on the system, since the filter uses it next tick.
    //   - _sense() already polled this tick

    // Saturate
    _tauSent = std::clamp(tau, -SMConfig::TAU_MAX, SMConfig::TAU_MAX);

    // Send, but only if in appropriate state
    if (_motorArmed(_state)) {
        command_odrv0_torque(_tauSent, false); // Telemetry already polled this cycle
    }

    // Set tau prev
    _tauPrev = _tauSent;

}

void FurataStateMachine::_sendTelemetry() {
    // Fill a FurataTelemetry from the SM's members and send it with
    // sendTelemetry_furata(). Which state must NOT send (see BOOT in the header)?

    FurataTelemetry ft;
    ft.state = static_cast<uint8_t>(_state);
    ft.sm_fault = static_cast<uint8_t>(_fault);
    ft.tau_cmd = _tauSent;
    memcpy(ft.x_hat, _x, sizeof(_x));
    ft.t1_meas = _t1Meas;
    ft.t2_meas = _t2Meas;

    if (_state != State::BOOT) {
        sendTelemetry_furata(ft);
    }
}

/* ===================================================================== */
/*  EVENTS                                                               */
/* ===================================================================== */

void FurataStateMachine::_post(Event e) {
    // Set the _events bit corresponding to the event
    _events |= (1u << static_cast<uint8_t>(e));
}

bool FurataStateMachine::_has(Event e) const {
    // Check if bit correspoing to event is set in _events
    return (_events >> static_cast<uint8_t>(e)) & 1u;
}

void FurataStateMachine::_readSerialCommands() {
    while (Serial.available() > 0) {
        char c = Serial.read();

        // Check for connection
        if (c == LOGGER_HANDSHAKE) {
            _post(Event::HOST_CONNECTED);
            _incoming = ""; // reset for next run
            // This means a connect could theoretically interrupt a "stop".
            // TODO: test
        } else if (c == '\n') {
            // Check for disconnection
            _incoming.trim();  // strips \r and any whitespace
            if (_incoming == STOP_MSG) {
                _post(Event::HOST_DISCONNECTED);
            }
            _incoming = "";  // reset for next run
        } else {
            _incoming += c;
            // TODO: check for buffer overflow
        }
    }
}
    // TODO: NON-BLOCKING: only read what's already available, never wait.
    // (Don't use check_for_shutdown_msg(): it stops the motor behind the SM's back.)
    //
    // Two kinds of input share the stream:
    //   - the raw handshake byte 0x01 (no newline): ack it, post HOST_CONNECTED.
    //     Handle it before it can end up in the line buffer.
    //   - text lines ending in '\n': the logger sends "stop" on shutdown
    //     -> HOST_DISCONNECTED. Accumulate in _rxBuf / _rxLen across ticks,
    //     since a line can arrive split over several calls.
    // What should happen if a line is longer than RX_BUF_LEN?

/* ===================================================================== */
/*  HELPERS                                                              */
/* ===================================================================== */

void FurataStateMachine::_seedFilterFromMeasurements() {
    // Whenever re-seeding filter, need guaranteed fresh telemetry
    _t2Meas = SMConfig::ENC_SIGN * _enc.read() * SMConfig::RAD_PER_PULSE;
    OdriveFeedback fb;
    // TODO: cap poll_telemetry loops, and enter fault on Fail
    do { poll_telemetry(); } while (!convert_current_odrv0_feedback(fb));
    _t1Meas = fb.pos_rad;

    float x0[NX] = {_t1Meas, _wrapPi(_t2Meas - kPi), 0.0, 0.0};  // `reset` doesn't re-center or wrap

    float P0[NX][NX]{}; // Diagonal, from config
    for (int i = 0; i < NX; i++) {
        for (int j = 0; j < NX; j++) {
            if (i==j) {
                P0[i][j] = SMConfig::P0_DIAG[i];
            }
        }
    }

    _kf.reset(x0, P0);
    _kf.getState(_x);  // Seed internal state estimate
}

bool FurataStateMachine::_motorArmed(State s) const {
    // return true for states that command torque (SWING_UP, BALANCE).
    // Note motor will ignore cmds when not in closed loop control.
    // Intent is mostly to ensure _tauSent reflects this.

    // Commandable states are {SWING_UP, BALANCE}
    return (s == State::SWING_UP) || (s == State::BALANCE) || (s == State::RESET);
}

uint32_t FurataStateMachine::_timeInStateMs() const {
    // unsigned subtraction handles wrap
    // Times tracked in ms.
    return millis() - _stateEntryMs;
}

/* ===================================================================== */
/*  CONTROL LAWS                                                         */
/* ===================================================================== */

float FurataStateMachine::_lqrTorque(const float x[NX]) const {
    // State feedback with LQRConfig::K.
    // K's state order and sign convention
    // must match x = [t1, dt2, t1d, t2d] (dt2 already wrapped).
    float law = 0.0;
    for (int i = 0; i < NX; i++) {
        float xi = x[i];
        if (i==0) {
            xi = x[i] - _t1_center;
        }
        law -= xi*LQRConfig::K[i];
    }

    return law;
}

float FurataStateMachine::_swingUpTorque(const float x[NX]) const {
    // Use Åström–Furuta energy pumping
    float energy = 0.5f*Arm2Config::J2zz_hat*(x[3]*x[3]) + Arm2Config::m2*9.81f*Arm2Config::l2*(cosf(x[1]) - 1);
    float law = -SMConfig::SWINGUP_GAIN * energy * x[3] * cosf(x[1]);

    return law;
}

/* ===================================================================== */
/*  MATH HELPER                                                          */
/* ===================================================================== */

float FurataStateMachine::_saturate(float v, float lim) {
    if (v < -lim) {
        v = -lim;
    } else if (v > lim) {
        v = lim;
    }

    return v;
}

float FurataStateMachine::_wrapPi(float a) {
    // Identical to FurataKFBase
    return atan2f(sinf(a), cosf(a));
}
