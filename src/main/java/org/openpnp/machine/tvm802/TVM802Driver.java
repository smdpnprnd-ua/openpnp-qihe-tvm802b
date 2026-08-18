package org.openpnp.machine.tvm802;

import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;

import org.openpnp.machine.reference.driver.AbstractReferenceDriver;
import org.openpnp.model.AxesLocation;
import org.openpnp.model.Length;
import org.openpnp.model.LengthUnit;
import org.openpnp.model.Motion.MoveToCommand;
import org.openpnp.spi.Actuator;
import org.openpnp.spi.Axis;
import org.openpnp.spi.Camera;
import org.openpnp.spi.ControllerAxis;
import org.openpnp.spi.HeadMountable;
import org.openpnp.spi.Machine;
import org.openpnp.spi.MotionPlanner.CompletionType;
import org.pmw.tinylog.Logger;
import org.simpleframework.xml.Attribute;
import org.simpleframework.xml.Root;

/**
 * Guarded first-stage driver for the TVM802B binary controller.
 *
 * This stage permits connect, INIT, STATUS, camera/light outputs, bounded X/Y
 * motion, guarded Z/X/Y homing and bounded manual N1 Z/A1 motion. Production
 * job motion remains blocked.
 */
@Root
public class TVM802Driver extends AbstractReferenceDriver {
    private static final int STATUS_LENGTH = 48;
    private static final double RAW_PER_MM = 32808.4;
    // X/Y are taught to controller raw zero at their home switches, then
    // parked 5 mm inside the working area. OpenPnP uses that parked point as
    // logical 0/0 and increases into the working area.
    private static final double XY_PARK_RAW_MM = -5.0;
    private static final double X_SOFT_LOW_MM = 0.0;
    private static final double X_SOFT_HIGH_MM = 430.0;
    private static final double Y_SOFT_LOW_MM = 0.0;
    private static final double Y_SOFT_HIGH_MM = 433.0;
    // 1600 full steps per motor revolution: 0.225 degree per 1000 raw.
    private static final double Z_RAW_PER_DEGREE = 1000.0 / 0.225;
    private static final double Z_SOFT_LOW_DEGREES = -39.0;
    private static final double Z_SOFT_HIGH_DEGREES = 35.0;
    private static final double A1_RAW_PER_DEGREE = 4444.4;
    private static final double ROTATION_SOFT_LOW_DEGREES = -180.0;
    private static final double ROTATION_SOFT_HIGH_DEGREES = 180.0;
    private static final int MOVE_TOLERANCE_RAW = (int) Math.ceil(0.05 * RAW_PER_MM);
    private static final double FINE_XY_MOVE_MM = 0.060;
    private static final int FINE_XY_MAX_VELOCITY = 150;
    private static final long FINE_XY_SETTLE_MS = 500;
    private static final double TEN_MM_JOG_DISTANCE = 10.0;
    private static final double TEN_MM_JOG_TOLERANCE = 0.001;
    private static final int TEN_MM_JOG_MAX_VELOCITY = 1000;
    private static final int TEN_MM_JOG_ACCELERATION = 1;
    private static final int TEN_MM_JOG_DECELERATION = 1;
    private static final double VISUAL_CORRECTION_MAX_DISTANCE_MM = 10.0;
    private static final int VISUAL_CORRECTION_MAX_VELOCITY = 500;
    private static final int VISUAL_CORRECTION_ACCELERATION = 1;
    private static final int VISUAL_CORRECTION_DECELERATION = 1;
    private static final int CAMERA_TRANSPORT_MAX_VELOCITY = 9000;
    private static final long MOVE_TIMEOUT_MS = 60_000;
    private static final long AUX_MOVE_TIMEOUT_MS = 10_000;
    private static final int AXIS_Z_INDEX = 1;
    private static final int AXIS_PEEL_INDEX = 0;
    private static final int AXIS_X_INDEX = 2;
    private static final int AXIS_A1_INDEX = 3;
    private static final int AXIS_Y_INDEX = 4;
    private static final int AXIS_A2_INDEX = 5;
    private static final int AXIS_Z_MASK = 0x02;
    private static final int AXIS_PEEL_MASK = 0x01;
    private static final int AXIS_X_MASK = 0x04;
    private static final int AXIS_A1_MASK = 0x08;
    private static final int AXIS_Y_MASK = 0x10;
    private static final int AXIS_A2_MASK = 0x20;
    private static final int ALL_AXIS_MASK = AXIS_PEEL_MASK | AXIS_Z_MASK
            | AXIS_X_MASK | AXIS_A1_MASK | AXIS_Y_MASK | AXIS_A2_MASK;
    private static final long X_HOME_LIMIT_MASK = 0x00000001L;
    private static final long X_OPPOSITE_LIMIT_MASK = 0x00000002L;
    private static final long Y_HOME_LIMIT_MASK = 0x00000004L;
    private static final long Y_OPPOSITE_LIMIT_MASK = 0x00000008L;
    private static final long Z_HOME_MASK = 0x00000020L;
    private static final long X_LIMIT_MASK = 0x00000003L;
    private static final long Y_LIMIT_MASK = 0x0000000CL;
    private static final long HOME_TIMEOUT_MS = 180_000;
    private static final long HOME_STOP_TIMEOUT_MS = 5_000;
    private static final long HOME_STALL_TIMEOUT_MS = 2_000;
    private static final int HOME_DEBOUNCE_SAMPLES = 3;
    private static final long GLOBAL_OFFSET_SETTLE_TIMEOUT_MS = 3_000;
    private static final int GLOBAL_OFFSET_STABLE_SAMPLES = 5;
    private static final int GLOBAL_OFFSET_STABLE_RAW_TOLERANCE = 2;
    private static final int Z_RAW_LIMIT = 312_000;
    private static final int Z_HOME_STEP_RAW = 1_000;
    private static final int Z_HOME_MAX_SCAN_RAW = 220_000;
    private static final int Z_HOME_RELEASE_RAW = 40_000;
    private static final int Z_HOME_VERIFY_SWING_RAW = 15_000;
    private static final int Z_HOME_TOLERANCE_RAW = 500;
    private static final long Z_HOME_MOVE_TIMEOUT_MS = 15_000;
    private static final String CAMERA_MUX_ACTUATOR = "Camera Mux";
    private static final String UPPER_CAMERA_LIGHT_ACTUATOR = "LIGHT_TOP";
    private static final String VACUUM_PUMP_ACTUATOR = "PUMP";
    private static final String N1_VACUUM_ACTUATOR = "A1";
    private static final String N2_VACUUM_ACTUATOR = "A2";
    private static final String PEEL_TEST_ACTUATOR = "PEEL_TEST";
    private static final String PRICK_PIN_ACTUATOR = "PRICK_PIN";
    // Camera selection and the fixed up-looking camera ring light are one
    // logical state. Clear every related output when leaving the Up camera so
    // its light can never remain on while that camera is inactive.
    private static final int CAMERA_MUX_ALL = 0x00008201;
    private static final int CAMERA_DOWN = 0x00000001;
    private static final int CAMERA_UP = 0x00008200;
    private static final int UPPER_CAMERA_LIGHT = 0x00000200;
    private static final int VACUUM_PUMP = 0x00000408;
    private static final int N1_VACUUM = 0x00000004;
    private static final int N2_VACUUM = 0x00002000;
    private static final int PRICK_PIN = 0x00004000;
    // PRICK_HOME is high only when the pneumatic prick pin is fully retracted.
    // There is no separate fully-extended switch.
    private static final long PRICK_HOME_MASK = 0x00080000L;
    private static final long PRICK_TRANSITION_TIMEOUT_MS = 1_500;
    private static final int PRICK_STABLE_SAMPLES = 3;
    // Give the pneumatic pin enough time to enter the sprocket hole before XY starts. The home
    // sensor only proves that the pin left Home; it does not prove full mechanical extension.
    private static final long PRICK_EXTEND_SETTLE_MS = 200;
    // Very short 4 mm commands can finish in about 85 ms. Keep the pin down for a deterministic
    // minimum cycle time so belt compliance and polymer tape cannot lag behind the carriage.
    private static final long FEED_MIN_DRAG_CYCLE_MS = 350;
    private static final int PEEL_TEST_DELTA_RAW = -100_000;
    // Hardware timing showed that a fixed -2,000,000 raw Peel move ended at
    // about 0.63 s while a 4 mm carrier drag needed about 0.91 s. Scale the
    // take-up travel from the real XY drag distance, with enough margin for
    // Peel to remain active until the carrier drag has completed.
    private static final int PEEL_RAW_PER_DRAG_MM = 800_000;
    private static final int MAX_FEED_PEEL_VELOCITY = 4_000;
    private static final int PEEL_TARGET_TOLERANCE_RAW = 1_000;
    private static final double MAX_FEED_DRAG_MM = 16.0;
    private static final int MAX_FEED_XY_VELOCITY = 80_000;
    private static final int MAX_Z_VELOCITY = 22_000;
    private static final int MAX_TRANSPORT_XY_VELOCITY = 20_000;
    private static final int MAX_FEED_X_ACCELERATION = 12;
    private static final int MAX_FEED_X_DECELERATION = 12;
    private static final int MAX_FEED_Y_ACCELERATION = 10;
    private static final int MAX_FEED_Y_DECELERATION = 10;
    // With the configured 50% OpenPnP slider this gives the tested
    // 15,000-unit transport profile, while leaving room to reduce speed.
    private static final double DEFAULT_TRANSPORT_SPEED_FACTOR = 1.5;
    private static final double DEFAULT_Z_SPEED_FACTOR = 0.5;

    @Attribute(required = false)
    private int feedMaxVelocity = MAX_FEED_XY_VELOCITY;
    @Attribute(required = false)
    private int feedXAcceleration = MAX_FEED_X_ACCELERATION;
    @Attribute(required = false)
    private int feedXDeceleration = MAX_FEED_X_DECELERATION;
    @Attribute(required = false)
    private int feedYAcceleration = MAX_FEED_Y_ACCELERATION;
    @Attribute(required = false)
    private int feedYDeceleration = MAX_FEED_Y_DECELERATION;
    @Attribute(required = false)
    private int zDownMaxVelocity = MAX_Z_VELOCITY;
    @Attribute(required = false)
    private int zUpMaxVelocity = MAX_Z_VELOCITY;
    @Attribute(required = false)
    private int transportXyMaxVelocity = MAX_TRANSPORT_XY_VELOCITY;
    /**
     * TVM802 fixtures reference boards and panels at their physical top-left
     * corner. The controller coordinates increase to the left and down, so a
     * top-level job object needs one X reflection. Child boards inherit that
     * reflection from their panel and must not be reflected again.
     */
    @Attribute(required = false)
    private boolean topLeftBoardCoordinates;
    /**
     * Optional machine-specific Z used for drag feeders that have not had a
     * pick height configured yet (their stored Z is still zero). NaN keeps
     * the standard OpenPnP behavior for configurations that do not opt in.
     */
    @Attribute(required = false)
    private double defaultFeederPickZ = Double.NaN;

    public boolean isTopLeftBoardCoordinates() {
        return topLeftBoardCoordinates;
    }

    public void setTopLeftBoardCoordinates(boolean topLeftBoardCoordinates) {
        this.topLeftBoardCoordinates = topLeftBoardCoordinates;
    }

    public double getDefaultFeederPickZ() {
        return defaultFeederPickZ;
    }

    public void setDefaultFeederPickZ(double defaultFeederPickZ) {
        this.defaultFeederPickZ = defaultFeederPickZ;
    }

    private boolean connected;
    private Socket socket;
    private InputStream input;
    private OutputStream output;
    private Status status;
    private int pendingAxisMask;
    private int pendingRawPeel;
    private int pendingRawZ;
    private int pendingRawX;
    private int pendingRawA1;
    private int pendingRawY;
    private boolean pendingFineX;
    private boolean pendingFineY;
    private boolean pendingSequentialPeel;
    private boolean pendingFeedCycle;
    private long pendingPeelStartedAt;
    private double nextFeedPeelSpeed = 1.0;
    private double nextFeedPeelPull = 1.0;
    private int deferredPeelDeltaRaw;
    private double deferredPeelSpeed = 1.0;
    private double deferredPeelPull = 1.0;
    private boolean deferredPeelPrepared;
    private boolean deferredPeelReady;
    private int pendingRawA2;
    private long pendingStartedAt;
    private boolean prickPinActive;
    private int commandedRawX;
    private int commandedRawY;
    private boolean commandedXyValid;
    private int lastLoggedQueueFree = -1;
    // Logical coordinate = raw controller coordinate + visual-homing offset.
    // The TVM802 controller has no G92 equivalent, so keep the working
    // coordinate correction in the driver and apply it in both directions.
    private double xGlobalOffsetMm;
    private double yGlobalOffsetMm;

    public TVM802Driver() {
        setCommunicationsType(CommunicationsType.tcp);
        setIpAddress("192.168.0.8");
        setPort(701);
        setConnectionKeepAlive(true);
        // Guarded jogs are allowed before homing, but OpenPnP must first adopt
        // the real X/Y coordinates reported by STATUS.
        setSyncInitialLocation(true);
        setAllowUnhomedMotion(true);
    }

    @Override
    public LengthUnit getUnits() {
        return LengthUnit.Millimeters;
    }

    public int getFeedMaxVelocity() {
        return feedMaxVelocity;
    }

    public void setFeedMaxVelocity(int value) {
        feedMaxVelocity = clamp(value, 1, MAX_FEED_XY_VELOCITY);
    }

    public int getFeedXAcceleration() {
        return feedXAcceleration;
    }

    public void setFeedXAcceleration(int value) {
        feedXAcceleration = clamp(value, 1, MAX_FEED_X_ACCELERATION);
    }

    public int getFeedXDeceleration() {
        return feedXDeceleration;
    }

    public void setFeedXDeceleration(int value) {
        feedXDeceleration = clamp(value, 1, MAX_FEED_X_DECELERATION);
    }

    public int getFeedYAcceleration() {
        return feedYAcceleration;
    }

    public void setFeedYAcceleration(int value) {
        feedYAcceleration = clamp(value, 1, MAX_FEED_Y_ACCELERATION);
    }

    public int getFeedYDeceleration() {
        return feedYDeceleration;
    }

    public void setFeedYDeceleration(int value) {
        feedYDeceleration = clamp(value, 1, MAX_FEED_Y_DECELERATION);
    }

    public int getZDownMaxVelocity() {
        return zDownMaxVelocity;
    }

    public void setZDownMaxVelocity(int value) {
        zDownMaxVelocity = clamp(value, 1, MAX_Z_VELOCITY);
    }

    public int getZUpMaxVelocity() {
        return zUpMaxVelocity;
    }

    public void setZUpMaxVelocity(int value) {
        zUpMaxVelocity = clamp(value, 1, MAX_Z_VELOCITY);
    }

    public int getTransportXyMaxVelocity() {
        return transportXyMaxVelocity;
    }

    public void setTransportXyMaxVelocity(int value) {
        transportXyMaxVelocity = clamp(value, 1, MAX_TRANSPORT_XY_VELOCITY);
    }

    private static int clamp(int value, int minimum, int maximum) {
        return Math.max(minimum, Math.min(maximum, value));
    }

    public synchronized void connect() throws Exception {
        if (connected) {
            return;
        }

        try {
            socket = new Socket();
            socket.connect(new InetSocketAddress(getIpAddress(), getPort()), 3000);
            socket.setSoTimeout(3000);
            socket.setTcpNoDelay(true);
            input = socket.getInputStream();
            output = socket.getOutputStream();

            write(new byte[] { 0x05, 0x00, 0x04, 0x00 });
            byte[] asciiAck = readExact(4);
            if (asciiAck[0] != 'O' || asciiAck[1] != 'K'
                    || asciiAck[2] != '\r' || asciiAck[3] != '\n') {
                throw new IOException("TVM802 INIT did not return ASCII OK");
            }

            byte[] initAck = readExact(4);
            if ((initAck[0] & 0xff) != 0x05) {
                throw new IOException("TVM802 INIT binary ACK opcode is not 0x05");
            }

            connected = true;
            status = readStatus();
            commandedRawX = status.rawX;
            commandedRawY = status.rawY;
            commandedXyValid = true;
            Logger.info(String.format(
                    "TVM802 connected guarded: inputs=0x%08X, raw X=%d, raw Y=%d",
                    status.inputs, status.rawX, status.rawY));
        }
        catch (Exception e) {
            closeSocket();
            throw e;
        }
    }

    @Override
    public synchronized void disconnect() throws Exception {
        closeSocket();
        connected = false;
        status = null;
        pendingAxisMask = 0;
        pendingSequentialPeel = false;
        pendingFeedCycle = false;
        prickPinActive = false;
        commandedXyValid = false;
        lastLoggedQueueFree = -1;
    }

    private void closeSocket() {
        if (socket != null) {
            try {
                socket.close();
            }
            catch (IOException ignored) {
            }
        }
        socket = null;
        input = null;
        output = null;
    }

    @Override
    public synchronized void setEnabled(boolean enabled) throws Exception {
        if (enabled) {
            connect();
            status = readStatus();
        }
        else {
            disconnect();
        }
    }

    private void ensureConnected() throws Exception {
        if (!connected) {
            connect();
        }
    }

    private void write(byte[] bytes) throws Exception {
        if (output == null) {
            throw new IOException("TVM802 binary socket is not connected");
        }
        output.write(bytes);
        output.flush();
    }

    private byte[] readExact(int length) throws Exception {
        if (input == null) {
            throw new IOException("TVM802 binary socket is not connected");
        }
        byte[] bytes = new byte[length];
        int offset = 0;
        while (offset < length) {
            int count = input.read(bytes, offset, length - offset);
            if (count < 0) {
                throw new IOException("TVM802 connection closed while reading");
            }
            offset += count;
        }
        return bytes;
    }

    private synchronized Status readStatus() throws Exception {
        ensureConnected();
        write(new byte[] { 0x00, 0x00, 0x00, 0x00 });

        // PROFILE, MOVE and STOP are normally treated as no-reply commands,
        // but this controller can leave their one-byte opcode echoes in the
        // TCP stream. Discard those echoes before consuming the 48-byte STATUS
        // frame, otherwise one stale byte permanently offsets every response.
        int discarded = 0;
        int opcode;
        do {
            opcode = readExact(1)[0] & 0xff;
            if (opcode != 0x00) {
                discarded++;
                Logger.debug(String.format(
                        "TVM802 discarded stale opcode 0x%02X before STATUS", opcode));
            }
            if (discarded > 16) {
                throw new IOException(
                        "TVM802 STATUS synchronization failed after 16 stale bytes");
            }
        }
        while (opcode != 0x00);

        byte[] packet = new byte[STATUS_LENGTH];
        packet[0] = 0x00;
        byte[] tail = readExact(STATUS_LENGTH - 1);
        System.arraycopy(tail, 0, packet, 1, tail.length);
        if (discarded > 0) {
            Logger.info("TVM802 STATUS resynchronized after " + discarded + " stale opcode(s)");
        }
        Status snapshot = Status.decode(packet);
        if (snapshot.queueFree != lastLoggedQueueFree) {
            Logger.info(String.format(
                    "TVM802 FIFO: queue_free=%d, sequence=%d",
                    snapshot.queueFree, snapshot.sequence));
            lastLoggedQueueFree = snapshot.queueFree;
        }
        return snapshot;
    }

    @Override
    public synchronized AxesLocation getReportedLocation(long timeout) throws Exception {
        status = readStatus();
        return synchronizeCoordinates(status);
    }

    private AxesLocation synchronizeCoordinates(Status snapshot) {
        AxesLocation reportedLocation = new AxesLocation(
                getAxes((org.openpnp.machine.reference.ReferenceMachine)
                        org.openpnp.model.Configuration.get().getMachine()),
                axis -> coordinateForAxis(axis, snapshot));
        // Report only to the driver-coordinate layer. The motion planner
        // propagates this to regular coordinates after completion while
        // reversing backlash compensation. Updating both layers here applies
        // the report in the wrong phase and corrupts subsequent relative jogs.
        reportedLocation.setToDriverCoordinates(this);
        return reportedLocation;
    }

    private Length coordinateForAxis(ControllerAxis axis, Status snapshot) {
        if (axis.getType() == Axis.Type.X) {
            int raw = commandedXyValid ? commandedRawX : snapshot.rawX;
            return new Length(XY_PARK_RAW_MM - raw / RAW_PER_MM
                    + xGlobalOffsetMm,
                    getUnits());
        }
        if (axis.getType() == Axis.Type.Y) {
            int raw = commandedXyValid ? commandedRawY : snapshot.rawY;
            return new Length(XY_PARK_RAW_MM - raw / RAW_PER_MM
                    + yGlobalOffsetMm,
                    getUnits());
        }
        if (axis.getType() == Axis.Type.Z && "rawZ".equals(axis.getName())) {
            return new Length(snapshot.rawZ / Z_RAW_PER_DEGREE, getUnits());
        }
        if (axis.getType() == Axis.Type.Rotation) {
            int raw = "rotationN2".equals(axis.getName()) ? snapshot.rawA2
                    : snapshot.rawA1;
            return new Length(raw / A1_RAW_PER_DEGREE, getUnits());
        }
        throw new IllegalStateException(
                "TVM802 guarded stage does not support axis " + axis.getName());
    }

    private Exception readOnly(String operation) {
        return new Exception(
                "TVM802 " + operation + " is disabled in the guarded X/Y stage");
    }

    @Override
    public synchronized void home(Machine machine) throws Exception {
        ensureConnected();
        stopAllAxesForHome();
        selectCamera(0.0);

        homeOpticalZ();
        homeLinearAxis("X", AXIS_X_INDEX, AXIS_X_MASK,
                X_HOME_LIMIT_MASK, X_OPPOSITE_LIMIT_MASK);
        homeLinearAxis("Y", AXIS_Y_INDEX, AXIS_Y_MASK,
                Y_HOME_LIMIT_MASK, Y_OPPOSITE_LIMIT_MASK);
        status = readStatus();
        commandedRawX = status.rawX;
        commandedRawY = status.rawY;
        commandedXyValid = true;
        // A mechanical home establishes the uncorrected controller frame.
        // Visual Home will immediately establish a new repeatable X/Y frame.
        xGlobalOffsetMm = 0.0;
        yGlobalOffsetMm = 0.0;
        synchronizeCoordinates(status);
        Logger.info("TVM802 guarded X/Y homing completed");
    }

    private void stopAllAxesForHome() throws Exception {
        stopAxes(ALL_AXIS_MASK);
        pendingAxisMask = 0;
        pendingRawZ = 0;
        pendingRawA1 = 0;
        pendingRawA2 = 0;
        commandedXyValid = false;

        long deadline = System.currentTimeMillis() + HOME_STOP_TIMEOUT_MS;
        while (System.currentTimeMillis() < deadline) {
            status = readStatus();
            boolean idle = true;
            for (int axisState : status.axisState) {
                if (axisState != 0) {
                    idle = false;
                    break;
                }
            }
            if (idle) {
                Logger.info("TVM802 all axes stopped before homing");
                return;
            }
            Thread.sleep(20);
        }
        throw new Exception("TVM802 failed to stop all axes before homing");
    }

    private void homeOpticalZ() throws Exception {
        sendZHomeProfile();
        status = stableZSnapshot();
        int firstDirection;
        if ((status.inputs & Z_HOME_MASK) != 0) {
            status = stepZUntilOutside(status.rawZ, 1);
            firstDirection = -1;
        }
        else {
            firstDirection = status.rawZ < 0 ? 1 : -1;
        }

        ZScan pass1 = scanZSlot(status.rawZ, firstDirection);
        ZScan pass2 = scanZSlot(pass1.endRaw, -firstDirection);
        double measuredCenter = (pass1.center + pass2.center) / 2.0;
        int targetCenter = (int) Math.round(measuredCenter / Z_HOME_STEP_RAW)
                * Z_HOME_STEP_RAW;
        Logger.info(String.format(
                "TVM802 Z optical center %.1f raw; target=%d", measuredCenter,
                targetCenter));

        moveZRawAndWait(status.rawZ, targetCenter);
        status = stableZSnapshot();
        if ((status.inputs & Z_HOME_MASK) == 0) {
            throw new Exception("TVM802 Z optical center does not assert Z_HOME");
        }

        teachAxisZero(AXIS_Z_MASK);
        status = stableZSnapshot();
        if (Math.abs(status.rawZ) > Z_HOME_TOLERANCE_RAW
                || (status.inputs & Z_HOME_MASK) == 0) {
            throw new Exception(String.format(
                    "TVM802 Z TEACH verification failed: raw=%d inputs=0x%08X",
                    status.rawZ, status.inputs));
        }

        moveZRawAndWait(status.rawZ, -Z_HOME_VERIFY_SWING_RAW);
        moveZRawAndWait(status.rawZ, 0);
        moveZRawAndWait(status.rawZ, Z_HOME_VERIFY_SWING_RAW);
        moveZRawAndWait(status.rawZ, 0);
        status = stableZSnapshot();
        if (Math.abs(status.rawZ) > Z_HOME_TOLERANCE_RAW
                || (status.inputs & Z_HOME_MASK) == 0) {
            throw new Exception("TVM802 Z verification did not return to optical zero");
        }
        Logger.info("TVM802 optical Z homing completed");
    }

    private Status stableZSnapshot() throws Exception {
        Boolean lastActive = null;
        int stable = 0;
        Status current = null;
        while (stable < HOME_DEBOUNCE_SAMPLES) {
            current = readStatus();
            boolean active = (current.inputs & Z_HOME_MASK) != 0;
            if (lastActive != null && active == lastActive.booleanValue()) {
                stable++;
            }
            else {
                lastActive = active;
                stable = 1;
            }
            if (stable < HOME_DEBOUNCE_SAMPLES) {
                Thread.sleep(20);
            }
        }
        return current;
    }

    private Status stepZUntilOutside(int startRaw, int direction) throws Exception {
        int currentRaw = startRaw;
        for (int travelled = Z_HOME_STEP_RAW; travelled <= Z_HOME_RELEASE_RAW;
                travelled += Z_HOME_STEP_RAW) {
            int target = startRaw + direction * travelled;
            moveZRawAndWait(currentRaw, target);
            currentRaw = target;
            Status current = stableZSnapshot();
            if ((current.inputs & Z_HOME_MASK) == 0) {
                return current;
            }
        }
        throw new Exception("TVM802 Z_HOME did not release within bounded distance");
    }

    private ZScan scanZSlot(int startRaw, int direction) throws Exception {
        int currentRaw = startRaw;
        Status previous = stableZSnapshot();
        if ((previous.inputs & Z_HOME_MASK) != 0) {
            // A pass can stop exactly on the optical edge and settle back to
            // active. Back out opposite to the requested scan direction and
            // restart from a confirmed inactive position.
            Logger.info("TVM802 Z optical scan started on slot edge; backing out");
            previous = stepZUntilOutside(previous.rawZ, -direction);
            startRaw = previous.rawZ;
            currentRaw = startRaw;
        }
        Integer enterRaw = null;
        for (int travelled = Z_HOME_STEP_RAW; travelled <= Z_HOME_MAX_SCAN_RAW;
                travelled += Z_HOME_STEP_RAW) {
            int target = startRaw + direction * travelled;
            moveZRawAndWait(currentRaw, target);
            currentRaw = target;
            Status current = stableZSnapshot();
            boolean wasActive = (previous.inputs & Z_HOME_MASK) != 0;
            boolean active = (current.inputs & Z_HOME_MASK) != 0;
            if (active != wasActive) {
                if (active) {
                    enterRaw = current.rawZ;
                }
                else if (enterRaw != null) {
                    return new ZScan(current.rawZ, enterRaw, current.rawZ);
                }
            }
            previous = current;
        }
        throw new Exception("TVM802 Z optical slot not crossed within bounded scan");
    }

    private void homeLinearAxis(String name, int axisIndex, int axisMask,
            long homeLimitMask, long oppositeLimitMask) throws Exception {
        status = readStatus();
        boolean homeLimitActive = (status.inputs & homeLimitMask) != 0;
        boolean oppositeLimitActive = (status.inputs & oppositeLimitMask) != 0;
        if (homeLimitActive && oppositeLimitActive) {
            throw new Exception("TVM802 " + name
                    + " homing blocked: both limits are active");
        }

        if (homeLimitActive || oppositeLimitActive) {
            long activeLimitMask = homeLimitActive
                    ? homeLimitMask : oppositeLimitMask;
            int releaseDirection = homeLimitActive ? -1 : 1;
            Logger.info(String.format(
                    "TVM802 %s releasing active %s limit before homing",
                    name, homeLimitActive ? "home" : "opposite"));
            sendSlowMotionProfile();
            moveHomeAxisAndWait(name, axisIndex, axisMask,
                    currentRaw(axisIndex) + releaseDirection * mmToRaw(5),
                    HOME_TIMEOUT_MS, true);
            requireStableInput(name, activeLimitMask, false, 2_000);
        }

        sendFastHomeProfile();
        searchHomeLimit(name, axisIndex, axisMask, homeLimitMask,
                currentRaw(axisIndex) + mmToRaw(450), HOME_TIMEOUT_MS);

        sendSlowMotionProfile();
        moveHomeAxisAndWait(name, axisIndex, axisMask,
                currentRaw(axisIndex) - mmToRaw(5), HOME_TIMEOUT_MS, true);
        requireStableInput(name, homeLimitMask, false, 2_000);

        searchHomeLimit(name, axisIndex, axisMask, homeLimitMask,
                currentRaw(axisIndex) + mmToRaw(10), HOME_TIMEOUT_MS);
        teachAxisZero(axisMask);
        status = readStatus();
        if (Math.abs(currentRaw(axisIndex)) > MOVE_TOLERANCE_RAW) {
            throw new Exception("TVM802 " + name + " TEACH zero verification failed");
        }

        moveHomeAxisAndWait(name, axisIndex, axisMask,
                -mmToRaw(5), HOME_TIMEOUT_MS, true);
        requireStableInput(name, homeLimitMask, false, 2_000);
        Logger.info("TVM802 " + name + " homed and parked at 5 mm");
    }

    private int mmToRaw(double millimeters) {
        return (int) Math.round(millimeters * RAW_PER_MM);
    }

    private int currentRaw(int axisIndex) {
        return axisIndex == AXIS_X_INDEX ? status.rawX : status.rawY;
    }

    private void searchHomeLimit(String name, int axisIndex, int axisMask,
            long limitMask, int targetRaw, long timeout) throws Exception {
        Logger.info(String.format(
                "TVM802 %s home search: raw=%d target=%d inputs=0x%08X event=%d",
                name, currentRaw(axisIndex), targetRaw, status.inputs, status.event));
        sendMove(axisMask, axisIndex == AXIS_X_INDEX ? targetRaw : status.rawX,
                axisIndex == AXIS_Y_INDEX ? targetRaw : status.rawY);
        long deadline = System.currentTimeMillis() + timeout;
        long lastMovementAt = System.currentTimeMillis();
        int lastRaw = currentRaw(axisIndex);
        int stable = 0;
        try {
            while (System.currentTimeMillis() < deadline) {
                status = readStatus();
                int raw = currentRaw(axisIndex);
                if (raw != lastRaw) {
                    lastRaw = raw;
                    lastMovementAt = System.currentTimeMillis();
                }
                stable = (status.inputs & limitMask) != 0 ? stable + 1 : 0;
                if (stable >= HOME_DEBOUNCE_SAMPLES) {
                    stopAxes(axisMask);
                    waitAxisIdle(name, axisIndex, 5_000);
                    return;
                }
                // STATUS can briefly report idle immediately after MOVE even
                // though the raw position has already started changing. Judge
                // a failed search by real position stalling, not by that
                // transitional axis-state sample.
                if (System.currentTimeMillis() - lastMovementAt
                        >= HOME_STALL_TIMEOUT_MS) {
                    throw new Exception(String.format(
                            "TVM802 %s home search stalled before limit: "
                            + "raw=%d target=%d inputs=0x%08X event=%d",
                            name, raw, targetRaw,
                            status.inputs, status.event));
                }
                Thread.sleep(20);
            }
            throw new Exception("TVM802 " + name + " home search timed out");
        }
        catch (Exception e) {
            stopAxes(axisMask);
            throw e;
        }
    }

    private void moveHomeAxisAndWait(String name, int axisIndex, int axisMask,
            int targetRaw, long timeout, boolean allowLimitReleaseEvent)
            throws Exception {
        sendMove(axisMask, axisIndex == AXIS_X_INDEX ? targetRaw : status.rawX,
                axisIndex == AXIS_Y_INDEX ? targetRaw : status.rawY);
        long deadline = System.currentTimeMillis() + timeout;
        long lastMovementAt = System.currentTimeMillis();
        int lastRaw = currentRaw(axisIndex);
        while (System.currentTimeMillis() < deadline) {
            status = readStatus();
            int raw = currentRaw(axisIndex);
            if (raw != lastRaw) {
                lastRaw = raw;
                lastMovementAt = System.currentTimeMillis();
            }
            if (status.event != 0
                    && !(allowLimitReleaseEvent && status.event == 2)) {
                stopAxes(axisMask);
                throw new Exception("TVM802 " + name
                        + " homing move controller event " + status.event);
            }
            if (status.axisState[axisIndex] == 0
                    && Math.abs(raw - targetRaw) <= MOVE_TOLERANCE_RAW) {
                return;
            }
            if (System.currentTimeMillis() - lastMovementAt
                    >= HOME_STALL_TIMEOUT_MS) {
                stopAxes(axisMask);
                throw new Exception(String.format(
                        "TVM802 %s homing move stalled: raw=%d target=%d "
                        + "inputs=0x%08X event=%d",
                        name, raw, targetRaw, status.inputs, status.event));
            }
            Thread.sleep(20);
        }
        stopAxes(axisMask);
        throw new Exception("TVM802 " + name + " homing move timed out");
    }

    private void waitAxisIdle(String name, int axisIndex, long timeout) throws Exception {
        long deadline = System.currentTimeMillis() + timeout;
        while (System.currentTimeMillis() < deadline) {
            status = readStatus();
            if (status.axisState[axisIndex] == 0) {
                return;
            }
            Thread.sleep(20);
        }
        throw new Exception("TVM802 " + name + " STOP did not reach idle");
    }

    private void requireStableInput(String name, long mask, boolean active,
            long timeout) throws Exception {
        long deadline = System.currentTimeMillis() + timeout;
        int stable = 0;
        while (System.currentTimeMillis() < deadline) {
            status = readStatus();
            boolean sample = (status.inputs & mask) != 0;
            stable = sample == active ? stable + 1 : 0;
            if (stable >= HOME_DEBOUNCE_SAMPLES) {
                return;
            }
            Thread.sleep(20);
        }
        throw new Exception("TVM802 " + name + " limit did not become "
                + (active ? "active" : "inactive"));
    }

    private void teachAxisZero(int axisMask) throws Exception {
        byte[] packet = new byte[28];
        packet[0] = 0x07;
        packet[2] = (byte) axisMask;
        write(packet);
    }

    private void sendMove(int axisMask, int rawX, int rawY) throws Exception {
        byte[] packet = ByteBuffer.allocate(28)
                .order(ByteOrder.LITTLE_ENDIAN)
                .put((byte) 0x08).put((byte) 0x00)
                .put((byte) axisMask).put((byte) 0x00)
                .putInt(0).putInt(0).putInt(rawX)
                .putInt(0).putInt(rawY).putInt(0)
                .array();
        write(packet);
    }

    @Override
    public synchronized void setGlobalOffsets(Machine machine,
            AxesLocation axesLocation) throws Exception {
        ensureConnected();
        if (pendingAxisMask != 0) {
            throw new Exception(
                    "TVM802 cannot set X/Y offsets while motion is pending");
        }
        status = readStableXyStatusForGlobalOffsets();
        ControllerAxis xAxis = axesLocation.getAxis(this, Axis.Type.X);
        ControllerAxis yAxis = axesLocation.getAxis(this, Axis.Type.Y);
        double physicalX = XY_PARK_RAW_MM - status.rawX / RAW_PER_MM;
        double physicalY = XY_PARK_RAW_MM - status.rawY / RAW_PER_MM;
        if (xAxis != null) {
            double desiredX = axesLocation.getCoordinate(xAxis, getUnits());
            xGlobalOffsetMm = desiredX - physicalX;
            xAxis.setDriverCoordinate(desiredX);
        }
        if (yAxis != null) {
            double desiredY = axesLocation.getCoordinate(yAxis, getUnits());
            yGlobalOffsetMm = desiredY - physicalY;
            yAxis.setDriverCoordinate(desiredY);
        }
        commandedRawX = status.rawX;
        commandedRawY = status.rawY;
        commandedXyValid = true;
        synchronizeCoordinates(status);
        Logger.info(String.format(
                "TVM802 visual-home offsets applied from stable RAW X=%d Y=%d, "
                + "physical X=%.5f Y=%.5f: X=%+.4f mm, Y=%+.4f mm",
                status.rawX, status.rawY, physicalX, physicalY,
                xGlobalOffsetMm, yGlobalOffsetMm));
    }

    private Status readStableXyStatusForGlobalOffsets() throws Exception {
        long deadline = System.currentTimeMillis() + GLOBAL_OFFSET_SETTLE_TIMEOUT_MS;
        int stableSamples = 0;
        int previousRawX = 0;
        int previousRawY = 0;
        Status current = null;
        while (System.currentTimeMillis() < deadline) {
            current = readStatus();
            boolean axesIdle = current.axisState[AXIS_X_INDEX] == 0
                    && current.axisState[AXIS_Y_INDEX] == 0;
            boolean rawStable = stableSamples > 0
                    && Math.abs(current.rawX - previousRawX)
                            <= GLOBAL_OFFSET_STABLE_RAW_TOLERANCE
                    && Math.abs(current.rawY - previousRawY)
                            <= GLOBAL_OFFSET_STABLE_RAW_TOLERANCE;
            if (axesIdle && (stableSamples == 0 || rawStable)) {
                stableSamples++;
                if (stableSamples >= GLOBAL_OFFSET_STABLE_SAMPLES) {
                    return current;
                }
            }
            else {
                stableSamples = axesIdle ? 1 : 0;
            }
            previousRawX = current.rawX;
            previousRawY = current.rawY;
            Thread.sleep(20);
        }
        throw new Exception("TVM802 X/Y did not settle before applying visual-home offsets");
    }

    @Override
    public synchronized void moveTo(HeadMountable hm, MoveToCommand move) throws Exception {
        ensureConnected();
        if (pendingAxisMask != 0) {
            // OpenPnP can submit consecutive manual jog commands before it
            // explicitly asks the driver for completion. The TVM802 cannot
            // queue motion packets, so serialize them here.
            waitForCompletion(hm, CompletionType.WaitForStillstand);
        }

        AxesLocation location0 = move.getLocation0();
        AxesLocation location1 = move.getLocation1();
        AxesLocation displacement = location0.motionSegmentTo(location1).drivenBy(this);

        for (ControllerAxis axis : displacement.getControllerAxes()) {
            if (axis.getType() != Axis.Type.X && axis.getType() != Axis.Type.Y
                    && axis.getType() != Axis.Type.Z
                    && axis.getType() != Axis.Type.Rotation) {
                throw readOnly("moveTo axis " + axis.getName());
            }
        }

        ControllerAxis xAxis = location1.getAxis(this, Axis.Type.X);
        ControllerAxis yAxis = location1.getAxis(this, Axis.Type.Y);
        ControllerAxis rawZAxis = null;
        ControllerAxis a1Axis = null;
        ControllerAxis a2Axis = null;
        for (ControllerAxis axis : displacement.getControllerAxes()) {
            if (axis.getType() == Axis.Type.Z && "rawZ".equals(axis.getName())) {
                rawZAxis = axis;
            }
            else if (axis.getType() == Axis.Type.Rotation) {
                if ("rotationN2".equals(axis.getName())) {
                    a2Axis = axis;
                }
                else {
                    a1Axis = axis;
                }
            }
        }
        boolean moveZ = rawZAxis != null;
        boolean moveX = displacement.getAxis(Axis.Type.X) != null;
        boolean moveA1 = a1Axis != null;
        boolean moveA2 = a2Axis != null;
        boolean moveY = displacement.getAxis(Axis.Type.Y) != null;
        boolean synchronizedFeed = false;
        int axisMask = (moveZ ? AXIS_Z_MASK : 0)
                | (moveX ? AXIS_X_MASK : 0)
                | (moveA1 ? AXIS_A1_MASK : 0)
                | (moveY ? AXIS_Y_MASK : 0)
                | (moveA2 ? AXIS_A2_MASK : 0);
        if (axisMask == 0) {
            return;
        }

        // The feeder approach completion has just refreshed STATUS. After
        // extending the prick pin, reuse that snapshot so the drag can start
        // immediately instead of inserting another blocking status round-trip.
        if (!prickPinActive || status == null) {
            status = readStatus();
        }
        // An OFF command can time out just before the pneumatic pin finally
        // reaches its Home sensor. In that case the physical state is safe,
        // but prickPinActive used to remain latched until disconnect and all
        // later XY transport was misclassified as a feeder drag. Trust the
        // dedicated Home input and recover automatically. Stale deferred Peel
        // work is cancelled because its original feed sequence has already
        // been interrupted.
        if (prickPinActive && (status.inputs & PRICK_HOME_MASK) != 0) {
            prickPinActive = false;
            deferredPeelPrepared = false;
            deferredPeelReady = false;
            pendingFeedCycle = false;
            Logger.warn("TVM802 prick pin state auto-cleared from confirmed Home input");
        }
        double targetX = location1.getCoordinate(xAxis, getUnits());
        double targetY = location1.getCoordinate(yAxis, getUnits());
        double physicalTargetX = targetX - xGlobalOffsetMm;
        double physicalTargetY = targetY - yGlobalOffsetMm;
        int rawX = (int) Math.round(
                (XY_PARK_RAW_MM - physicalTargetX) * RAW_PER_MM);
        int rawY = (int) Math.round(
                (XY_PARK_RAW_MM - physicalTargetY) * RAW_PER_MM);
        if (moveX && isAxisLimitBlocking(status, AXIS_X_INDEX,
                X_HOME_LIMIT_MASK, X_OPPOSITE_LIMIT_MASK, rawX)) {
            throw new Exception(String.format(
                    "TVM802 X jog blocked only toward active limit "
                    + "(inputs=0x%08X)",
                    status.inputs));
        }
        if (moveY && isAxisLimitBlocking(status, AXIS_Y_INDEX,
                Y_HOME_LIMIT_MASK, Y_OPPOSITE_LIMIT_MASK, rawY)) {
            throw new Exception(String.format(
                    "TVM802 Y jog blocked only toward active limit "
                    + "(inputs=0x%08X)",
                    status.inputs));
        }
        if ((moveZ && status.axisState[AXIS_Z_INDEX] != 0)
                || (moveX && status.axisState[AXIS_X_INDEX] != 0)
                || (moveA1 && status.axisState[AXIS_A1_INDEX] != 0)
                || (moveY && status.axisState[AXIS_Y_INDEX] != 0)
                || (moveA2 && status.axisState[AXIS_A2_INDEX] != 0)) {
            throw new Exception("TVM802 jog blocked: a requested axis is already busy");
        }
        if (isBlockingXyEvent(status)) {
            throw new Exception("TVM802 X/Y jog blocked by controller event " + status.event);
        }

        double targetZ = moveZ ? location1.getCoordinate(rawZAxis, getUnits())
                : status.rawZ / Z_RAW_PER_DEGREE;
        double targetA1 = moveA1 ? location1.getCoordinate(a1Axis, getUnits())
                : status.rawA1 / A1_RAW_PER_DEGREE;
        double targetA2 = moveA2 ? location1.getCoordinate(a2Axis, getUnits())
                : status.rawA2 / A1_RAW_PER_DEGREE;
        if (physicalTargetX < X_SOFT_LOW_MM
                || physicalTargetX > X_SOFT_HIGH_MM
                || physicalTargetY < Y_SOFT_LOW_MM
                || physicalTargetY > Y_SOFT_HIGH_MM) {
            throw new Exception(String.format(
                    "TVM802 physical XY target outside soft limits: X=%.3f "
                    + "(%.1f..%.1f), Y=%.3f (%.1f..%.1f)",
                    physicalTargetX, X_SOFT_LOW_MM, X_SOFT_HIGH_MM,
                    physicalTargetY, Y_SOFT_LOW_MM, Y_SOFT_HIGH_MM));
        }
        double requestedRawZ = targetZ * Z_RAW_PER_DEGREE;
        int rawZ;
        if (moveZ && Math.abs(requestedRawZ - status.rawZ) > 0.5
                && Math.abs(requestedRawZ - status.rawZ) < 1000.0) {
            // The controller accepts whole rocker degrees only. Preserve the
            // user's requested direction for sub-quantum cam-axis jogs.
            rawZ = status.rawZ
                    + (requestedRawZ > status.rawZ ? 1000 : -1000);
        }
        else {
            rawZ = (int) Math.round(requestedRawZ / 1000.0) * 1000;
        }
        int rawA1 = (int) Math.round(targetA1 * 4.4444) * 1000;
        int rawA2 = (int) Math.round(targetA2 * 4.4444) * 1000;

        double deltaZ = Math.abs(rawZ - status.rawZ) / Z_RAW_PER_DEGREE;
        double deltaX = Math.abs(rawX - status.rawX) / RAW_PER_MM;
        double deltaY = Math.abs(rawY - status.rawY) / RAW_PER_MM;
        double feedDragDistance = Math.hypot(deltaX, deltaY);
        // Select user-visible motion profiles from the requested OpenPnP
        // segment, not from the controller's actual stopping error. Otherwise
        // repeated 10 mm jogs alternate unpredictably between profiles.
        double requestedDeltaX = moveX ? Math.abs(targetX
                - location0.getCoordinate(xAxis, getUnits())) : 0.0;
        double requestedDeltaY = moveY ? Math.abs(targetY
                - location0.getCoordinate(yAxis, getUnits())) : 0.0;
        double requestedXyDistance = Math.hypot(
                requestedDeltaX, requestedDeltaY);
        boolean visualCorrection = hm instanceof Camera && moveX && moveY
                && requestedXyDistance > 0.0
                && requestedXyDistance
                        <= VISUAL_CORRECTION_MAX_DISTANCE_MM;
        boolean cameraTransport = hm instanceof Camera && moveX && moveY
                && requestedXyDistance
                        > VISUAL_CORRECTION_MAX_DISTANCE_MM;
        // ReferenceDragFeeder emits a zero-distance XY command immediately
        // after lowering the prick pin. Recognize only the subsequent real
        // tape-drag motion as a feeder move.
        boolean feederDrag = prickPinActive
                && feedDragDistance > MOVE_TOLERANCE_RAW / RAW_PER_MM;
        // This controller replaces an active immediate move when a second
        // 0x08 arrives, so Peel cannot run as a separate parallel command.
        // Keep it disabled while testing the verified fast carrier drag.
        synchronizedFeed = false;
        double peelPullFactor = 1.0;
        if (feederDrag && feedDragDistance > MAX_FEED_DRAG_MM) {
            throw new Exception(String.format(
                    "TVM802 feeder drag exceeds %.1f mm: "
                    + "distance=%.3f, dX=%.3f, dY=%.3f",
                    MAX_FEED_DRAG_MM, feedDragDistance, deltaX, deltaY));
        }
        if (moveZ && (targetZ < Z_SOFT_LOW_DEGREES
                || targetZ > Z_SOFT_HIGH_DEGREES)) {
            throw new Exception(String.format(
                    "TVM802 guarded rocker move rejected: target=%.3f deg, "
                    + "delta=%.3f deg, allowed=%.1f..%.1f deg",
                    targetZ, deltaZ, Z_SOFT_LOW_DEGREES,
                    Z_SOFT_HIGH_DEGREES));
        }
        if (moveA1 && (targetA1 < ROTATION_SOFT_LOW_DEGREES
                || targetA1 > ROTATION_SOFT_HIGH_DEGREES)) {
            throw new Exception(String.format(
                    "TVM802 A1 target outside rotation limits: %.3f "
                    + "(%.1f..%.1f)",
                    targetA1, ROTATION_SOFT_LOW_DEGREES,
                    ROTATION_SOFT_HIGH_DEGREES));
        }
        if (moveA2 && (targetA2 < ROTATION_SOFT_LOW_DEGREES
                || targetA2 > ROTATION_SOFT_HIGH_DEGREES)) {
            throw new Exception(String.format(
                    "TVM802 A2 target outside rotation limits: %.3f "
                    + "(%.1f..%.1f)",
                    targetA2, ROTATION_SOFT_LOW_DEGREES,
                    ROTATION_SOFT_HIGH_DEGREES));
        }
        if (feederDrag) {
            // ReferenceDragFeeder passes its Feed Speed percentage as the
            // motion nominal speed. Make the OpenPnP field control the real
            // TVM802 drag profile, capped at the tested configured maximum.
            double feedSpeedFactor = Math.max(0.01,
                    Math.min(1.0, move.getMotion().getNominalSpeed()));
            double peelSpeedFactor = nextFeedPeelSpeed;
            peelPullFactor = nextFeedPeelPull;
            nextFeedPeelSpeed = 1.0;
            nextFeedPeelPull = 1.0;
            sendFeedXyMotionProfile(feedSpeedFactor);
            deferredPeelDeltaRaw = -Math.max(1, (int) Math.round(
                    feedDragDistance * PEEL_RAW_PER_DRAG_MM * peelPullFactor));
            deferredPeelSpeed = peelSpeedFactor;
            deferredPeelPull = peelPullFactor;
            deferredPeelPrepared = true;
            deferredPeelReady = false;
        }
        else {
            double speedFactor = Math.max(0.01,
                    Math.min(1.0, move.getMotion().getNominalSpeed()));
            sendTransportMotionProfile(moveZ, rawZ, status.rawZ,
                    requestedXyDistance, visualCorrection, cameraTransport,
                    speedFactor);
        }
        int rawPeel = status.rawPeel;
        byte[] packet = ByteBuffer.allocate(28)
                .order(ByteOrder.LITTLE_ENDIAN)
                .put((byte) 0x08)
                .put((byte) 0x00)
                .put((byte) axisMask)
                .put((byte) 0x00)
                .putInt(rawPeel)
                .putInt(rawZ)
                .putInt(rawX)
                .putInt(rawA1)
                .putInt(rawY)
                .putInt(rawA2)
                .array();
        write(packet);

        pendingAxisMask = axisMask;
        pendingRawPeel = rawPeel;
        pendingRawZ = rawZ;
        pendingRawX = rawX;
        pendingRawA1 = rawA1;
        pendingRawY = rawY;
        pendingFineX = moveX && deltaX <= FINE_XY_MOVE_MM;
        pendingFineY = moveY && deltaY <= FINE_XY_MOVE_MM;
        pendingSequentialPeel = false;
        pendingFeedCycle = feederDrag;
        pendingPeelStartedAt = 0;
        pendingRawA2 = rawA2;
        pendingStartedAt = System.currentTimeMillis();
        Logger.info(String.format(
                "TVM802 guarded jog: mask=0x%02X, Peel=%d, Z=%.3f (%d), X=%.3f (%d), "
                + "A1=%.3f (%d), Y=%.3f (%d), A2=%.3f (%d)",
                axisMask, rawPeel, targetZ, rawZ, targetX, rawX,
                targetA1, rawA1, targetY, rawY, targetA2, rawA2));
        if (feederDrag) {
            Logger.info(String.format(
                    "TVM802 feeder drag without Peel: drag=%.3f mm",
                    feedDragDistance));
        }
    }

    @Override
    public synchronized boolean isMotionPending() {
        return pendingAxisMask != 0;
    }

    @Override
    public synchronized void waitForCompletion(HeadMountable hm, CompletionType completionType)
            throws Exception {
        ensureConnected();
        if (pendingAxisMask == 0) {
            status = readStatus();
            synchronizeCoordinates(status);
            return;
        }

        boolean xyMove = (pendingAxisMask & (AXIS_X_MASK | AXIS_Y_MASK)) != 0;
        boolean feedCycle = pendingFeedCycle;
        boolean dragCompletionLogged = false;
        boolean peelCompletionLogged = false;
        long deadline = System.currentTimeMillis()
                + (xyMove ? MOVE_TIMEOUT_MS : AUX_MOVE_TIMEOUT_MS);
        while (true) {
            status = readStatus();
            boolean xLimitBlocked = (pendingAxisMask & AXIS_X_MASK) != 0
                    && isAxisLimitBlocking(status, AXIS_X_INDEX,
                            X_HOME_LIMIT_MASK, X_OPPOSITE_LIMIT_MASK,
                            pendingRawX);
            boolean yLimitBlocked = (pendingAxisMask & AXIS_Y_MASK) != 0
                    && isAxisLimitBlocking(status, AXIS_Y_INDEX,
                            Y_HOME_LIMIT_MASK, Y_OPPOSITE_LIMIT_MASK,
                            pendingRawY);
            if (isBlockingXyEvent(status) || xLimitBlocked || yLimitBlocked) {
                stopAxes(pendingAxisMask);
                pendingAxisMask = 0;
                pendingRawZ = 0;
                pendingRawA1 = 0;
                pendingRawA2 = 0;
                pendingSequentialPeel = false;
                deferredPeelPrepared = false;
                deferredPeelReady = false;
                pendingFeedCycle = false;
                throw new Exception("TVM802 controller event during X/Y jog: " + status.event);
            }

            boolean zComplete = (pendingAxisMask & AXIS_Z_MASK) == 0
                    || (status.axisState[AXIS_Z_INDEX] == 0
                    && Math.abs(status.rawZ - pendingRawZ) <= Z_HOME_TOLERANCE_RAW);
            boolean peelComplete = (pendingAxisMask & AXIS_PEEL_MASK) == 0
                    || (status.axisState[AXIS_PEEL_INDEX] == 0
                    && Math.abs(status.rawPeel - pendingRawPeel)
                            <= PEEL_TARGET_TOLERANCE_RAW);
            boolean fineSettled = System.currentTimeMillis() - pendingStartedAt
                    >= FINE_XY_SETTLE_MS;
            boolean xComplete = (pendingAxisMask & AXIS_X_MASK) == 0
                    || (status.axisState[AXIS_X_INDEX] == 0
                    && (pendingFineX && fineSettled
                    || !pendingFineX && Math.abs(status.rawX - pendingRawX)
                            <= MOVE_TOLERANCE_RAW));
            boolean a1Complete = (pendingAxisMask & AXIS_A1_MASK) == 0
                    || (status.axisState[AXIS_A1_INDEX] == 0
                    && Math.abs(status.rawA1 - pendingRawA1) <= 100);
            boolean yComplete = (pendingAxisMask & AXIS_Y_MASK) == 0
                    || (status.axisState[AXIS_Y_INDEX] == 0
                    && (pendingFineY && fineSettled
                    || !pendingFineY && Math.abs(status.rawY - pendingRawY)
                            <= MOVE_TOLERANCE_RAW));
            boolean a2Complete = (pendingAxisMask & AXIS_A2_MASK) == 0
                    || (status.axisState[AXIS_A2_INDEX] == 0
                    && Math.abs(status.rawA2 - pendingRawA2) <= 500);
            boolean dragAxesComplete = xComplete && yComplete;
            boolean dragHoldComplete = System.currentTimeMillis() - pendingStartedAt
                    >= FEED_MIN_DRAG_CYCLE_MS;
            boolean dragComplete = dragAxesComplete && (!feedCycle || dragHoldComplete);
            if (feedCycle && dragComplete && !dragCompletionLogged) {
                dragCompletionLogged = true;
                Logger.info("TVM802 feeder drag axis complete at "
                        + (System.currentTimeMillis() - pendingStartedAt) + " ms");
            }
            if (feedCycle && pendingSequentialPeel && dragComplete) {
                byte[] peelPacket = ByteBuffer.allocate(28)
                        .order(ByteOrder.LITTLE_ENDIAN)
                        .put((byte) 0x08).put((byte) 0x00)
                        .put((byte) AXIS_PEEL_MASK).put((byte) 0x00)
                        .putInt(pendingRawPeel).putInt(pendingRawZ)
                        .putInt(pendingRawX).putInt(pendingRawA1)
                        .putInt(pendingRawY).putInt(pendingRawA2)
                        .array();
                write(peelPacket);
                pendingAxisMask |= AXIS_PEEL_MASK;
                pendingSequentialPeel = false;
                pendingPeelStartedAt = System.currentTimeMillis();
                Logger.info("TVM802 feeder sequential Peel started after XY completion");
                continue;
            }
            if (feedCycle && (pendingAxisMask & AXIS_PEEL_MASK) != 0
                    && peelComplete && !peelCompletionLogged) {
                peelCompletionLogged = true;
                Logger.info("TVM802 feeder sequential Peel complete: peel="
                        + (System.currentTimeMillis() - pendingPeelStartedAt)
                        + " ms, total="
                        + (System.currentTimeMillis() - pendingStartedAt) + " ms");
            }
            if (peelComplete && zComplete && xComplete && a1Complete
                    && yComplete && a2Complete) {
                boolean completedFeedCycle = pendingFeedCycle;
                if ((pendingAxisMask & AXIS_X_MASK) != 0) {
                    commandedRawX = pendingFineX ? status.rawX : pendingRawX;
                    commandedXyValid = true;
                }
                if ((pendingAxisMask & AXIS_Y_MASK) != 0) {
                    commandedRawY = pendingFineY ? status.rawY : pendingRawY;
                    commandedXyValid = true;
                }
                pendingAxisMask = 0;
                pendingSequentialPeel = false;
                pendingFeedCycle = false;
                if (completedFeedCycle && deferredPeelPrepared) {
                    deferredPeelReady = true;
                    Logger.info("TVM802 deferred Peel armed after X/Y completion");
                }
                synchronizeCoordinates(status);
                return;
            }

            if (System.currentTimeMillis() >= deadline) {
                int mask = pendingAxisMask;
                stopAxes(mask);
                pendingAxisMask = 0;
                pendingSequentialPeel = false;
                deferredPeelPrepared = false;
                deferredPeelReady = false;
                pendingFeedCycle = false;
                throw new Exception("TVM802 guarded jog timed out; STOP sent");
            }
            Thread.sleep(20);
        }
    }

    private void sendSlowMotionProfile() throws Exception {
        int[] accel = { 3, 3, 3, 3, 3, 3 };
        int[] decel = { 3, 3, 3, 3, 3, 3 };
        int[] velocity = { 6000, 1, 1, 500, 1, 500 };
        sendMotionProfile(AXIS_PEEL_INDEX, accel, decel, velocity);
    }

    private void sendFeedMotionProfile(double peelSpeedFactor,
            double peelPullFactor) throws Exception {
        int[] accel = { 8, 3, 3, 3, 3, 3 };
        int[] decel = { 8, 3, 3, 3, 3, 3 };
        // When Peel Pull is increased, scale the velocity by the same amount
        // so the longer take-up move can still finish near the XY drag. Never
        // exceed the tested Peel velocity limit.
        int peelVelocity = clamp((int) Math.round(MAX_FEED_PEEL_VELOCITY
                * peelSpeedFactor * peelPullFactor), 1,
                MAX_FEED_PEEL_VELOCITY);
        int[] velocity = { peelVelocity, 1, 1, 500, 1, 500 };
        sendMotionProfile(AXIS_PEEL_INDEX, accel, decel, velocity);
        Logger.info(String.format(
                "TVM802 feeder Peel profile: speed=%.1f%%, pull=%.1f%%, velocity=%d",
                peelSpeedFactor * 100.0, peelPullFactor * 100.0,
                peelVelocity));
    }

    public synchronized void prepareSynchronizedFeed(double peelSpeed,
            double peelPull) {
        nextFeedPeelSpeed = Math.max(0.01, Math.min(1.0, peelSpeed));
        nextFeedPeelPull = Math.max(0.5, Math.min(1.5, peelPull));
    }

    private void sendFeedXyMotionProfile(double feedSpeedFactor) throws Exception {
        // Stock mode 11 for the short prick-pin tape drag. Configure both
        // possible drag directions; left feeders use X and rear feeders Y.
        int[] accel = { 3, 3, feedXAcceleration, 3, feedYAcceleration, 3 };
        int[] decel = { 3, 3, feedXDeceleration, 3, feedYDeceleration, 3 };
        int feedVelocity = (int) Math.round(feedMaxVelocity
                * feedSpeedFactor);
        int[] velocity = { 1000, 1, feedVelocity, 500, feedVelocity, 500 };
        sendMotionProfile(AXIS_X_INDEX, accel, decel, velocity);
        sendMotionProfile(AXIS_Y_INDEX, accel, decel, velocity);
        Logger.info(String.format(
                "TVM802 feeder XY profile: %.1f%%, velocity=%d",
                feedSpeedFactor * 100.0, feedVelocity));
    }

    private void sendTransportMotionProfile(boolean moveZ, int targetRawZ,
            int currentRawZ, double requestedXyDistance,
            boolean visualCorrection, boolean cameraTransport,
            double speedFactor) throws Exception {
        int[] accel = { 3, 3, 3, 3, 3, 3 };
        int[] decel = { 3, 3, 3, 3, 3, 3 };
        int xyVelocity = Math.max(1, (int) Math.round(
                transportXyMaxVelocity * DEFAULT_TRANSPORT_SPEED_FACTOR
                        * speedFactor));
        String profile = "transport";
        if (requestedXyDistance > 0.0
                && requestedXyDistance <= FINE_XY_MOVE_MM) {
            xyVelocity = Math.min(xyVelocity, FINE_XY_MAX_VELOCITY);
            profile = "fine";
        }
        else if (visualCorrection) {
            xyVelocity = Math.min(xyVelocity,
                    VISUAL_CORRECTION_MAX_VELOCITY);
            accel[AXIS_X_INDEX] = VISUAL_CORRECTION_ACCELERATION;
            accel[AXIS_Y_INDEX] = VISUAL_CORRECTION_ACCELERATION;
            decel[AXIS_X_INDEX] = VISUAL_CORRECTION_DECELERATION;
            decel[AXIS_Y_INDEX] = VISUAL_CORRECTION_DECELERATION;
            profile = "visual-correction";
        }
        else if (Math.abs(requestedXyDistance - TEN_MM_JOG_DISTANCE)
                <= TEN_MM_JOG_TOLERANCE) {
            xyVelocity = Math.min(xyVelocity, TEN_MM_JOG_MAX_VELOCITY);
            accel[AXIS_X_INDEX] = TEN_MM_JOG_ACCELERATION;
            accel[AXIS_Y_INDEX] = TEN_MM_JOG_ACCELERATION;
            decel[AXIS_X_INDEX] = TEN_MM_JOG_DECELERATION;
            decel[AXIS_Y_INDEX] = TEN_MM_JOG_DECELERATION;
            profile = "10-mm-jog";
        }
        else if (cameraTransport) {
            xyVelocity = Math.min(xyVelocity,
                    CAMERA_TRANSPORT_MAX_VELOCITY);
            profile = "camera-transport";
        }
        int zMaximum = targetRawZ < currentRawZ
                ? zDownMaxVelocity : zUpMaxVelocity;
        int zVelocity = Math.max(1, (int) Math.round(
                zMaximum * DEFAULT_Z_SPEED_FACTOR * speedFactor));
        Logger.info(String.format(
                "TVM802 transport profile: type=%s, requested=%.4f mm, "
                + "speed=%.1f%%, XY velocity=%d, accel=%d, decel=%d",
                profile, requestedXyDistance, speedFactor * 100.0,
                xyVelocity, accel[AXIS_X_INDEX], decel[AXIS_X_INDEX]));
        int[] velocity = { 1000, zVelocity, xyVelocity, 500, xyVelocity, 500 };
        // Opcode 0x06 byte 2 selects one target axis. The controller only
        // applies that axis' entry from the six-value tables.
        sendMotionProfile(AXIS_X_INDEX, accel, decel, velocity);
        sendMotionProfile(AXIS_Y_INDEX, accel, decel, velocity);
        if (moveZ) {
            sendMotionProfile(AXIS_Z_INDEX, accel, decel, velocity);
        }
    }

    private boolean isBlockingXyEvent(Status snapshot) {
        if (snapshot.event == 0) {
            return false;
        }
        // Event 2 is an X/Y limit event. The direction-aware checks determine
        // whether the move goes farther into the switch or safely releases it.
        // Event 2 can remain latched after the switch is released.
        return snapshot.event != 2;
    }

    private boolean isAxisLimitBlocking(Status snapshot, int axisIndex,
            long homeLimitMask, long oppositeLimitMask, int targetRaw) {
        int currentRaw = axisIndex == AXIS_X_INDEX
                ? snapshot.rawX : snapshot.rawY;
        // Controller raw increases toward home and decreases toward the
        // opposite end of travel.
        boolean towardHome = targetRaw > currentRaw;
        boolean towardOpposite = targetRaw < currentRaw;
        return ((snapshot.inputs & homeLimitMask) != 0 && towardHome)
                || ((snapshot.inputs & oppositeLimitMask) != 0
                        && towardOpposite);
    }

    private void sendFastHomeProfile() throws Exception {
        int[] accel = { 3, 3, 5, 3, 5, 3 };
        int[] decel = { 3, 3, 5, 3, 5, 3 };
        int[] velocity = { 2000, 1000, 3000, 2000, 3000, 2000 };
        sendMotionProfile(2, accel, decel, velocity);
    }

    private void sendZHomeProfile() throws Exception {
        int[] accel = { 3, 3, 3, 3, 3, 3 };
        int[] decel = { 3, 3, 3, 3, 3, 3 };
        int[] velocity = { 2000, 1000, 15000, 2000, 15000, 2000 };
        sendMotionProfile(2, accel, decel, velocity);
    }

    private void sendMotionProfile(int targetAxis, int[] accel, int[] decel,
            int[] velocity)
            throws Exception {
        ByteBuffer buffer = ByteBuffer.allocate(76).order(ByteOrder.LITTLE_ENDIAN);
        buffer.put((byte) 0x06).put((byte) 0x00)
                .put((byte) targetAxis).put((byte) 0x00);
        for (int value : accel) {
            buffer.putInt(value);
        }
        for (int value : decel) {
            buffer.putInt(value);
        }
        for (int value : velocity) {
            buffer.putInt(value);
        }
        write(buffer.array());
    }

    private void stopAxes(int axisMask) throws Exception {
        write(new byte[] { 0x09, 0x00, (byte) axisMask, 0x00, 0, 0, 0, 0 });
    }

    private void moveZRawAndWait(int startRaw, int targetRaw) throws Exception {
        if (targetRaw < -Z_RAW_LIMIT || targetRaw > Z_RAW_LIMIT) {
            throw new Exception("TVM802 Z target exceeds recovered raw limits: "
                    + targetRaw);
        }
        byte[] packet = ByteBuffer.allocate(28)
                .order(ByteOrder.LITTLE_ENDIAN)
                .put((byte) 0x08).put((byte) 0x00)
                .put((byte) AXIS_Z_MASK).put((byte) 0x00)
                .putInt(0).putInt(targetRaw).putInt(status.rawX)
                .putInt(0).putInt(status.rawY).putInt(0)
                .array();
        write(packet);

        long deadline = System.currentTimeMillis() + Z_HOME_MOVE_TIMEOUT_MS;
        boolean movementObserved = false;
        while (System.currentTimeMillis() < deadline) {
            status = readStatus();
            if (status.axisState[AXIS_Z_INDEX] != 0
                    || Math.abs(status.rawZ - startRaw) > Z_HOME_TOLERANCE_RAW) {
                movementObserved = true;
            }
            if (movementObserved && status.axisState[AXIS_Z_INDEX] == 0
                    && Math.abs(status.rawZ - targetRaw) <= Z_HOME_TOLERANCE_RAW) {
                return;
            }
            Thread.sleep(20);
        }
        stopAxes(AXIS_Z_MASK);
        throw new Exception(String.format(
                "TVM802 Z raw target timeout: target=%d actual=%d inputs=0x%08X event=%d",
                targetRaw, status.rawZ, status.inputs, status.event));
    }

    @Override
    public void actuate(Actuator actuator, boolean on) throws Exception {
        if (CAMERA_MUX_ACTUATOR.equals(actuator.getName())) {
            selectCamera(on ? 1.0 : 0.0);
            return;
        }
        if (UPPER_CAMERA_LIGHT_ACTUATOR.equals(actuator.getName())) {
            setUpperCameraLight(on);
            return;
        }
        if (VACUUM_PUMP_ACTUATOR.equals(actuator.getName())) {
            setVacuumOutput("pump", VACUUM_PUMP, on);
            return;
        }
        if (N1_VACUUM_ACTUATOR.equals(actuator.getName())) {
            setVacuumOutput("N1 vacuum", N1_VACUUM, on);
            return;
        }
        if (N2_VACUUM_ACTUATOR.equals(actuator.getName())) {
            setVacuumOutput("N2 vacuum", N2_VACUUM, on);
            return;
        }
        if (PEEL_TEST_ACTUATOR.equals(actuator.getName())) {
            if (on) {
                movePeelTestStep();
            }
            return;
        }
        if (PRICK_PIN_ACTUATOR.equals(actuator.getName())) {
            setVacuumOutput("prick pin", PRICK_PIN, on);
            waitForPrickPinState(on);
            prickPinActive = on;
            if (!on && deferredPeelReady) {
                runDeferredPeelAfterPinUp();
            }
            return;
        }
        throw readOnly("actuate(boolean) for " + actuator.getName());
    }

    @Override
    public void actuate(Actuator actuator, double value) throws Exception {
        if (CAMERA_MUX_ACTUATOR.equals(actuator.getName())) {
            selectCamera(value);
            return;
        }
        if (UPPER_CAMERA_LIGHT_ACTUATOR.equals(actuator.getName())) {
            setUpperCameraLight(Math.abs(value) >= 0.001);
            return;
        }
        if (VACUUM_PUMP_ACTUATOR.equals(actuator.getName())
                || N1_VACUUM_ACTUATOR.equals(actuator.getName())
                || N2_VACUUM_ACTUATOR.equals(actuator.getName())
                || PRICK_PIN_ACTUATOR.equals(actuator.getName())) {
            actuate(actuator, Math.abs(value) >= 0.001);
            return;
        }
        if (PEEL_TEST_ACTUATOR.equals(actuator.getName())) {
            actuate(actuator, Math.abs(value) >= 0.001);
            return;
        }
        throw readOnly("actuate(double) for " + actuator.getName());
    }

    /**
     * Interlock feeder motion against the real prick-pin home input. Extension
     * is confirmed when the pin leaves Home and then receives the stock 50 ms
     * pneumatic settle time. Retraction is not complete until Home is stable.
     */
    private void waitForPrickPinState(boolean extended) throws Exception {
        long deadline = System.currentTimeMillis() + PRICK_TRANSITION_TIMEOUT_MS;
        int stable = 0;
        while (System.currentTimeMillis() < deadline) {
            status = readStatus();
            boolean home = (status.inputs & PRICK_HOME_MASK) != 0;
            boolean expected = extended ? !home : home;
            if (expected) {
                stable++;
                if (stable >= PRICK_STABLE_SAMPLES) {
                    if (extended) {
                        Thread.sleep(PRICK_EXTEND_SETTLE_MS);
                    }
                    Logger.info("TVM802 prick pin "
                            + (extended ? "extended and settled" : "fully retracted"));
                    return;
                }
            }
            else {
                stable = 0;
            }
            Thread.sleep(20);
        }
        throw new Exception("TVM802 prick pin failed to "
                + (extended ? "leave the home sensor before feed"
                        : "reach the home sensor after feed"));
    }

    private synchronized void movePeelTestStep() throws Exception {
        ensureConnected();
        status = readStatus();
        int startRaw = status.rawPeel;
        int targetRaw = Math.addExact(startRaw, PEEL_TEST_DELTA_RAW);

        sendSlowMotionProfile();
        byte[] packet = ByteBuffer.allocate(28)
                .order(ByteOrder.LITTLE_ENDIAN)
                .put((byte) 0x08).put((byte) 0x00)
                .put((byte) AXIS_PEEL_MASK).put((byte) 0x00)
                .putInt(targetRaw).putInt(status.rawZ).putInt(status.rawX)
                .putInt(status.rawA1).putInt(status.rawY).putInt(status.rawA2)
                .array();
        write(packet);

        long deadline = System.currentTimeMillis() + AUX_MOVE_TIMEOUT_MS;
        while (System.currentTimeMillis() < deadline) {
            status = readStatus();
            if (status.axisState[AXIS_PEEL_INDEX] == 0
                    && Math.abs(status.rawPeel - targetRaw)
                            <= PEEL_TARGET_TOLERANCE_RAW) {
                Logger.info(String.format(
                        "TVM802 peel test step complete: %d -> %d raw",
                        startRaw, status.rawPeel));
                return;
            }
            Thread.sleep(20);
        }
        stopAxes(AXIS_PEEL_MASK);
        throw new Exception(String.format(
                "TVM802 peel test timeout: target=%d actual=%d event=%d",
                targetRaw, status.rawPeel, status.event));
    }

    private synchronized void setVacuumOutput(String outputName, int mask,
            boolean on) throws Exception {
        ensureConnected();
        sendOutput(on, mask);
        Logger.info("TVM802 " + outputName + " " + (on ? "on" : "off"));
    }

    /**
     * Expose the two controller vacuum ADC channels through OpenPnP's normal
     * vacuum-sense actuator interface. Part detection remains opt-in in the
     * nozzle-tip configuration (measurement method None by default).
     */
    @Override
    public synchronized String actuatorRead(Actuator actuator) throws Exception {
        ensureConnected();
        status = readStatus();
        if (N1_VACUUM_ACTUATOR.equals(actuator.getName())) {
            Logger.debug("TVM802 N1 vacuum raw " + status.vacuum1Raw);
            return Integer.toString(status.vacuum1Raw);
        }
        if (N2_VACUUM_ACTUATOR.equals(actuator.getName())) {
            Logger.debug("TVM802 N2 vacuum raw " + status.vacuum2Raw);
            return Integer.toString(status.vacuum2Raw);
        }
        throw readOnly("actuatorRead for " + actuator.getName());
    }

    private void runDeferredPeelAfterPinUp() throws Exception {
        deferredPeelReady = false;
        deferredPeelPrepared = false;
        sendFeedMotionProfile(deferredPeelSpeed, deferredPeelPull);
        status = readStatus();
        int startRaw = status.rawPeel;
        int targetRaw = Math.addExact(startRaw, deferredPeelDeltaRaw);
        byte[] packet = ByteBuffer.allocate(28)
                .order(ByteOrder.LITTLE_ENDIAN)
                .put((byte) 0x08).put((byte) 0x00)
                .put((byte) AXIS_PEEL_MASK).put((byte) 0x00)
                .putInt(targetRaw).putInt(status.rawZ).putInt(status.rawX)
                .putInt(status.rawA1).putInt(status.rawY).putInt(status.rawA2)
                .array();
        write(packet);
        long startedAt = System.currentTimeMillis();
        long deadline = startedAt + AUX_MOVE_TIMEOUT_MS;
        while (System.currentTimeMillis() < deadline) {
            status = readStatus();
            if (status.axisState[AXIS_PEEL_INDEX] == 0
                    && Math.abs(status.rawPeel - targetRaw)
                            <= PEEL_TARGET_TOLERANCE_RAW) {
                Logger.info("TVM802 deferred Peel after pin-up complete: "
                        + (System.currentTimeMillis() - startedAt) + " ms");
                return;
            }
            Thread.sleep(20);
        }
        stopAxes(AXIS_PEEL_MASK);
        throw new Exception(String.format(
                "TVM802 deferred Peel timeout: target=%d actual=%d event=%d",
                targetRaw, status.rawPeel, status.event));
    }

    private synchronized void setUpperCameraLight(boolean on) throws Exception {
        ensureConnected();
        sendOutput(on, UPPER_CAMERA_LIGHT);
        Logger.info("TVM802 upper camera light " + (on ? "on" : "off"));
    }

    private synchronized void selectCamera(double value) throws Exception {
        ensureConnected();

        final int target;
        final String camera;
        if (Math.abs(value) < 0.001) {
            target = CAMERA_DOWN;
            camera = "down";
        }
        else if (Math.abs(value - 1.0) < 0.001) {
            target = CAMERA_UP;
            camera = "up";
        }
        else {
            throw new Exception(
                    "TVM802 Camera Mux accepts only value 0 (down) or 1 (up)");
        }

        // The up-camera light is a separate output from the video mux.
        if (target == CAMERA_DOWN) {
            sendOutput(false, UPPER_CAMERA_LIGHT);
            Logger.info("TVM802 upper camera light off");
        }
        sendOutput(false, CAMERA_MUX_ALL);
        sendOutput(true, target);
        Logger.info("TVM802 camera mux selected " + camera);
    }

    private void sendOutput(boolean on, int mask) throws Exception {
        byte[] packet = ByteBuffer.allocate(8)
                .order(ByteOrder.LITTLE_ENDIAN)
                .putInt(on ? 0x14 : 0x15)
                .putInt(mask)
                .array();
        write(packet);
        // Output commands take effect immediately. Their one-byte opcode echo
        // is intentionally consumed by readStatus() together with the other
        // stale command echoes. Waiting for it here adds a 1–2 second pause
        // around every prick-pin transition on this controller.
    }

    @Override
    public boolean isUsingLetterVariables() {
        return false;
    }

    private static final class Status {
        private final int sequence;
        private final int queueFree;
        private final long inputs;
        private final int rawPeel;
        private final int rawZ;
        private final int rawX;
        private final int rawA1;
        private final int rawY;
        private final int rawA2;
        private final int[] axisState;
        private final int vacuum1Raw;
        private final int vacuum2Raw;
        private final int event;

        private Status(int sequence, int queueFree, long inputs, int rawPeel,
                int rawZ, int rawX, int rawA1, int rawY, int rawA2,
                int[] axisState, int vacuum1Raw, int vacuum2Raw, int event) {
            this.sequence = sequence;
            this.queueFree = queueFree;
            this.inputs = inputs;
            this.rawPeel = rawPeel;
            this.rawZ = rawZ;
            this.rawX = rawX;
            this.rawA1 = rawA1;
            this.rawY = rawY;
            this.rawA2 = rawA2;
            this.axisState = axisState;
            this.vacuum1Raw = vacuum1Raw;
            this.vacuum2Raw = vacuum2Raw;
            this.event = event;
        }

        private static Status decode(byte[] packet) {
            ByteBuffer buffer = ByteBuffer.wrap(packet).order(ByteOrder.LITTLE_ENDIAN);
            int sequence = packet[1] & 0xff;
            int queueFree = packet[2] & 0xff;
            long inputs = Integer.toUnsignedLong(buffer.getInt(8));
            int rawPeel = buffer.getInt(12);
            int rawZ = buffer.getInt(16);
            int rawX = buffer.getInt(20);
            int rawA1 = buffer.getInt(24);
            int rawY = buffer.getInt(28);
            int rawA2 = buffer.getInt(32);
            int[] axisState = new int[6];
            for (int axis = 0; axis < axisState.length; axis++) {
                axisState[axis] = packet[36 + axis] & 0xff;
            }
            int vacuum1Raw = Short.toUnsignedInt(buffer.getShort(42));
            int vacuum2Raw = Short.toUnsignedInt(buffer.getShort(44));
            int event = packet[46] & 0xff;
            return new Status(sequence, queueFree, inputs, rawPeel, rawZ, rawX,
                    rawA1, rawY, rawA2, axisState, vacuum1Raw, vacuum2Raw,
                    event);
        }
    }

    private static final class ZScan {
        private final int endRaw;
        private final double center;

        private ZScan(int endRaw, int enterRaw, int exitRaw) {
            this.endRaw = endRaw;
            this.center = (enterRaw + exitRaw) / 2.0;
        }
    }
}
