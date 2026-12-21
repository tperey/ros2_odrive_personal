#ifndef FURATA_STATE_MACHINE_HPP
#define FURATA_STATE_MACHINE_HPP

#include <cstdint>
#include <optional>
#include <Encoder.h>
#include <FurataKFBase.hpp>
#include <OdriveCANWrapper.hpp>

/*
 * FurataStateMachine -- drives the ODrive Furata pendulum
 * -------------------------------------------------------
 * TEMPLATE: function bodies are TODOs to fill in (see FurataStateMachine.cpp).
 *
 * OWNERSHIP
 *   main creates the Encoder and the filter (KF / EKF / UKF) and passes them in
 *   by reference. The SM is their only user. The ODrive is the file-static
 *   module in OdriveCANWrapper -- the SM just calls its free functions.
 *   The KF and the ODrive wrapper never talk to each other; the SM moves floats.
 *
 * WHO CALLS WHAT
 *   main.setup() --> begin()   once: hardware init, seed filter, _entry(BOOT). Never blocks on the PC.
 *   main.loop()  --> tick()    every DT, forever
 *                      |-- _transitionTo(next)   only if state changes
 *                      |      |-- _exit(old)
 *                      |      '-- _entry(new)
 *                      '-- _during(state)        every tick
 *
 * tick() ORDER (same skeleton in every state)
 *   1. _sense()              t1 from ODrive, t2 from encoder
 *   2. _estimate()           kf.step(tau_prev, t1, t2), x_hat
 *   3. _checkEvents()        serial, thresholds, faults -> event bits
 *   4. _handleEvents()       global rules first, then per-state. Each rule may act
 *                            (effect) and/or return a new state.
 *      _transitionTo()       exit(old) -> switch -> entry(new). At most ONE per tick.
 *   5. _during(state)        returns tau for the (possibly new) state
 *   6. _actuate(tau)         saturate, send (only if motor armed), store tau_prev
 *   7. _sendTelemetry()      last, every tick EXCEPT in BOOT (see BOOT below)
 *
 * RULES
 *   - Only _transitionTo() calls _exit/_entry (plus the one _entry in begin()).
 *   - _during() returns tau and NEVER changes _state.
 *
 * THREE KINDS OF ACTION -- put each where it belongs
 *   entry / exit     true of a STATE however you got there (arm, disarm, reseed)
 *                    -> _entry / _exit
 *   effect           belongs to ONE event in ONE state (e.g. ack the logger on
 *                    HOST_CONNECTED in BOOT) -> inside that rule in _handleEvents,
 *                    before it returns. Note: runs BEFORE exit(old).
 *   internal         react to an event but STAY in the state (no exit/entry)
 *                    -> a rule in _handleEvents that acts and does NOT return
 *
 *   Not a self-transition (A -> A): that would re-run exit(A) + entry(A).
 *
 * STATES
 *   state     | entry                     | during          | out
 *   ----------+---------------------------+-----------------+------------------------------------
 *   BOOT      | make sure the axis is     | tau = 0,        | HOST_CONNECTED -> IDLE
 *             | idle (can arrive here     | NO telemetry    |   (effect: ack the logger)
 *             | from an armed state)      |                 |
 *   IDLE      | axis idle                 | tau = 0         | PEND_SETTLED -> SWING_UP
 *   SWING_UP  | arm axis, reseed KF       | swing-up law    | CAUGHT -> BALANCE
 *             |                           |                 | SWINGUP_TIMEOUT -> IDLE
 *   BALANCE   | (optional)                | LQR             | FELL -> IDLE
 *   FAULT     | axis idle, NON-blocking   | tau = 0         | TBD (your call)
 *   GLOBAL (checked first): ODRIVE_FAULT / T1_LIMIT -> FAULT
 *                           HOST_DISCONNECTED -> BOOT   (from any state but BOOT; FAULT: your call)
 *
 *   There are no operator commands: the PC only connects (0x01) and leaves
 *   ("stop" line, or the serial link drops). Starting is automatic once the
 *   pendulum has settled hanging down.
 *
 * BOOT -- waiting for the PC logger
 *   Handshake (logger_teensy_node.py): the PC sends 0x01 every 200 ms until it
 *   reads a 0x10 byte back, then flushes its input buffer and starts parsing.
 *   - The reader posts HOST_CONNECTED on 0x01. BOOT's rule for it sends the 0x10
 *     ack as an effect, then -> IDLE. Elsewhere it is ignored (no ack), so a new
 *     logger only connects if the SM got back to BOOT: disconnect detection must
 *     be reliable, or a hard-killed logger leaves the next one hanging.
 *   - 0x01 is a raw byte, not a text line: check it BEFORE the line buffer.
 *   - NO telemetry in BOOT: the logger treats ANY 0x10 byte as the ack, and a
 *     float or timestamp in a packet can contain one -> false ack.
 *   - Sense + estimate still run, so the UKF is settled by the time IDLE starts.
 *   - Faults still apply (heartbeat lost -> FAULT).
 *
 * LEAVING (HOST_DISCONNECTED -> BOOT)
 *   Posted when the logger sends its "stop\n" line on shutdown, and/or when you
 *   detect the serial link dropped some other way (hard kill, unplug). Look at
 *   what Teensy's USB Serial exposes about the host side for the second one.
 */

enum class State : uint8_t {
    IDLE     = 0,
    SWING_UP = 1,
    BALANCE  = 2,
    FAULT    = 3,
    BOOT     = 4,   // initial state; appended so logged state numbers don't shift
    RESET    = 5    // force pendulum to fall for another swing up run
};

/*
 * EVENTS -- how they flow through one tick
 * ----------------------------------------
 *   COLLECT  _checkEvents() posts EVERY event that is true right now (serial
 *            commands, thresholds, faults) into _events. It doesn't care what
 *            state we're in -- it just reports the world.
 *   HANDLE   _handleEvents(s) reads the whole set, runs any effects / internal
 *            reactions, and returns ONE next state; _transitionTo() does the
 *            exit/entry.
 *   DROP     _events is cleared at the start of the next tick. Anything not
 *            acted on is discarded.
 *
 * _event queue is represented as a SET (bitmask), i.e. a uint with bits set
 * corresponding to events
 * WHY A SET (bitmask), NOT AN ORDERED QUEUE
 *   Everything posted in one tick happened "at the same time" at 1 ms
 *   resolution. Their order is just the order of the ifs in _checkEvents(),
 *   not real timing -- so order carries no information worth storing.
 *
 * MULTIPLE EVENTS IN ONE TICK -> PRIORITY, NOT ARRIVAL ORDER
 *   _handleEvents checks rules from most to least important. Rules that change
 *   state return on the first that fires; internal reactions act and fall
 *   through, so they never block a lower-priority transition:
 *       1. ODRIVE_FAULT / T1_LIMIT  -> FAULT       (global)
 *       2. HOST_DISCONNECTED        -> BOOT        (global)
 *       3. per-state events         (e.g. HOST_CONNECTED, PEND_SETTLED, CAUGHT, FELL)
 *   e.g. HOST_DISCONNECTED and CAUGHT in the same tick while SWING_UP -> BOOT, not BALANCE.
 *
 * AT MOST ONE TRANSITION PER TICK
 *   We do NOT transition on the first event and keep processing the rest in the
 *   new state. That would chain (SWING_UP -> BALANCE -> IDLE in one tick) and run
 *   entry actions -- some block ~150 ms -- for states we never really occupy.
 *
 * WHY DROPPING IS SAFE
 *   - Condition events (CAUGHT, FELL, T1_LIMIT, faults) are re-posted every tick
 *     while true, so nothing real is lost.
 *   - One-shot events (HOST_CONNECTED, HOST_DISCONNECTED) fire once. If they don't
 *     apply in the current state they're ignored on purpose.
 *   A real queue would only be needed for one-shot events that arrive BETWEEN
 *   ticks and must survive until a later state can use them. None here do.
 *
 * ADDING AN EVENT
 *   1. Add it to the enum below (before COUNT, max 32 total).
 *   2. Post it in _checkEvents().
 *   3. Handle it in _handleEvents() at the right priority, in the states
 *      where it matters. Decide: transition, effect + transition, or internal.
 */
enum class Event : uint8_t {
    PEND_SETTLED = 0,  // pendulum hanging down and still (you define the test)
    CAUGHT,            // near upright and slow enough to catch
    FELL,              // too far from upright
    SWINGUP_TIMEOUT,   // swing-up took too long
    T1_LIMIT,          // arm angle out of range
    ODRIVE_FAULT,      // axis error or heartbeat lost
    HOST_CONNECTED,    // serial 0x01 handshake byte from the PC logger
    HOST_DISCONNECTED, // logger sent "stop", or the serial link dropped
    BALANCE_TIMEOUT,  // stop a balance run, to redo swing up, for data logging
    RESET_TIMEOUT,     // return to idle after forcing pendulum to fall, for data logging
    COUNT              // keep last (must be <= 32)
};

// Why we are in FAULT. Sent in telemetry (not printed: Serial carries binary packets).
enum class FaultCode : uint8_t {
    NONE                  = 0,
    T1_LIMIT              = 1,
    ODRIVE_AXIS_ERROR     = 2,
    ODRIVE_HEARTBEAT_LOST = 3,
    ESTIMATE_INVALID      = 4,   // NaN / inf in x_hat
};

class FurataStateMachine {
public:
    static constexpr int NX = FurataKFBase::NX;

    FurataStateMachine(Encoder& enc, FurataKFBase& kf);

    void begin(const FrictionCompParams& fcp, const float* cogging_map = nullptr, float anticog_percent_to_use = 0.0);   // once, from setup()
    void tick();    // every DT, from loop()

    State     state() const { return _state; }
    FaultCode fault() const { return _fault; }

private:
    // ---- Injected (owned by main) ----
    Encoder&      _enc;
    FurataKFBase& _kf;

    // ---- Machine state ----
    State     _state        = State::BOOT;
    FaultCode _fault        = FaultCode::NONE;
    uint32_t  _stateEntryMs = 0;   // millis() at last _entry()

    // ---- Per-tick data ----
    float    _t1Meas  = 0.0f;  // [rad] from ODrive
    float    _t2Meas  = 0.0f;  // [rad] RAW pendulum angle, from encoder
    float    _x[NX]   = {};    // x_hat = [t1, dt2, t1d, t2d]
    float    _tauCmd  = 0.0f;  // what _during asked for
    float    _tauSent = 0.0f;  // after saturation / arming gate
    float    _tauPrev = 0.0f;  // fed to kf.step() next tick
    uint32_t _events  = 0;     // Event bitmask, this tick only

    // ---- Serial line buffer (for the logger's "stop" line) ----
    static constexpr char LOGGER_HANDSHAKE = 0x01, MY_HANDSHAKE = 0x10;
    static constexpr char STOP_MSG[] = "stop";
    String _incoming = "";


    // ---- tick() steps ----
    void  _sense();
    void  _estimate();
    void  _checkEvents();
    std::optional<State> _handleEvents(State s);   // effects + internal reactions, returns next state
    void  _transitionTo(std::optional<State> next);
    void  _entry(State s);
    float _during(State s);
    void  _exit(State s);
    void  _actuate(float tau);
    void  _sendTelemetry();

    // ---- Events ----
    void _post(Event e);
    bool _has(Event e) const;
    void _readSerialCommands();   // non-blocking: 0x01 -> HOST_CONNECTED, "stop" line -> HOST_DISCONNECTED

    // ---- Helpers ----
    void     _seedFilterFromMeasurements();  // kf.reset(x0 from _t1Meas/_t2Meas, P0)
    bool     _motorArmed(State s) const;     // does this state send torque?
    uint32_t _timeInStateMs() const;

    // ---- Control laws (pure math on x_hat) ----
    float _t1_center = 0.0f;
    float _lqrTorque(const float x[NX]) const;
    float _swingUpTorque(const float x[NX]) const;

    // ---- Math ----
    static float _saturate(float v, float lim);
    static float _wrapPi(float a);   // into (-pi, pi]
};

#endif
