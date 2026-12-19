"""
Complete UAVX Protocol Enums
Mirrors the C header files (params.h, telem.h, protocol_constants.h, etc.)
All enums start at 0 as per C convention

Calibration and flight-safety work 2026-09-27 by OpenCode, Big Pickle & Friends.
"""

from enum import IntEnum, Enum, IntFlag
from typing import Dict


# ============================================================================
# Packet Tags (from telem.h PacketTags enum)
# ============================================================================
class PacketTag(IntEnum):
    """UAVX packet tags - matches telem.h PacketTags (reserved slots kept)"""
    UNKNOWN = 0
    UNUSED_LEV = 1
    UNUSED_NAV = 2
    UNUSED_MICROPILOT = 3
    UNUSED_WAY = 4
    UNUSED_AIRFRAME = 5
    UNUSED_NAV_UPDATE = 6
    UNUSED_BASIC = 7
    UNUSED_RESTART = 8
    UNUSED_TRIMBLE = 9
    UNUSED_MESSAGE = 10
    UNUSED_ENVIRONMENT = 11
    UNUSED_BEACON = 12
    # UAVX packets start at 13
    # --- Flight / Nav / Control / RC / Config ---
    FLIGHT = 13
    NAV_UAVX = 14
    UNUSED_STATS = 15
    CONTROL = 16
    MIN = 18
    ORIGIN = 19
    WP = 20
    UNUSED_MISSION = 21
    RC_CHANNELS = 22
    # --- Parameter block (write / readback / commit / image) ---
    PARAM = 17
    PARAM_TAGGED_READ = 71
    PARAM_COMMIT = 72
    PARAM_IMAGE = 77
    # --- Miscellaneous / request-response ---
    REQUEST = 50
    ACK = 51
    MISC = 52
    UNUSED_NOISE = 53
    BB = 54
    UNUSED_INERTIAL = 55
    UNUSED_MINIMOSD = 56
    TUNING = 57
    META_REQ = 58
    GUIDANCE = 59
    # --- Test / setup ---
    TEST_REQUEST = 73
    TEST_RESPONSE = 74
    AFNAME_SET = 75
    I2C_ERRORS = 76
    REBOOT = 78
    STATE = 79  # flight/boot-state breadcrumb, one byte, emitted on change
    BB_DOWNLOAD = 80  # ground-only SD block: u32 block + u32 CRC + 512 B
    GPS_DETAIL = 81  # paged GNSS constellation/satellite/UBX detail
    DIAG_AXIS = 82   # high-rate in-flight single/dual axis diagnostic
    THROTTLE = 83    # ConditionThrottle demand / command / rule
    UNUSED_ALTITUDE_CONTROL = 60
    PHYS = 61  # Config.Phys[] readback/stage (measured PHYS inputs)
    CALIBRATION = 62
    AFNAME = 63
    WIND = 64
    UNUSED_TRACK = 65
    SERIAL_PORTS = 66
    EXECUTION_TIME = 67
    REBOOT_INFO = 68
    LINK_STATS = 69
    INIT_STATE = 70
    FRSKY = 99


# ============================================================================
# Magnetometer Failure Reasons (from hmc5xxx_mag.h MagFailReasons enum)
# Streamed as the trailing byte of the I2C/SPI health packet (Tag=76).
# ============================================================================
class MagFailReason(IntEnum):
    """Cause of the last magnetometer failure."""
    NONE = 0
    IO = 1
    OVERFLOW = 2
    NULL = 3
    UNCALIBRATED = 4
    DEGENERATE = 5
    ABSENT = 6


# ============================================================================
# MISC Commands (from telem.h MiscComms enum)
# ============================================================================
class MiscCommand(IntEnum):
    """MISC packet commands - matches telem.h MiscComms"""
    CAL_IMU = 0           # Calibrate IMU (Gyro + Accel)
    CAL_MAG = 1           # Calibrate Magnetometer
    LB = 2                # Loopback test
    UNUSED = 3            # Unused
    BB_DUMP_UNUSED = 4    # slot retained: black-box dump removed with Trace 2026-11-19
    GPS_PASS_THRU_UNUSED = 5   # Slot retained: GPS pass-through removed
    CAL_ACC = 6           # Calibrate Accelerometer only
    # Slot 7 retained, retired 2026-09-28. Was the blocking two-temperature
    # "gyro only" hot calibration. The gyro bias now comes from the per-launch
    # grab (ErectRateGyros) and its temperature gradient is learned at that
    # same grab, so the routine was removed from the FC and there is nothing
    # left to send here. The wire value is kept so the enum indices of
    # everything after it do not shift.
    CAL_GYRO_RETIRED = 7
    BOOTLOADER = 8        # Enter bootloader
    # Slot 9 = GPS_INIT reserved (removed: blocked the FC main loop ~9.4s → IWDG reset)
    FORCE_DEFAULTS = 10   # Reset all params to embedded defaults
    SET_NAV_MODE = 11     # Set NavMode RC channel value: 0=Low(PIC), 1=Middle(Hold/Mission), 2=High(RTH)
    # Slot 12 retained: black-box log cycling removed with the black-box remnants 2026-11-19. Wire value kept so ESC_PROG=13 does not shift.
    CYCLE_BB_LOG_UNUSED = 12
    ESC_PROG = 13         # Enter ESC programming (4way/MSP runtime feed-through)
    UNUSED_14 = 14        # Retired in-flight diagnostic axis selector
    SD_CARD_TEST = 15     # Bench-only SD card sector read probe
    RESET_BB_MANIFEST = 16  # Ground-only: blank the raw SD flight index
    BB_DOWNLOAD = 17       # Ground-only: fetch one 512 B SD block (tag 80 data)


# ============================================================================
# Telemetry Types (from telem.h TelemetryTypes enum)
# ============================================================================
class TelemetryType(IntEnum):
    """Reserved telemetry slots - matches telem.h TelemetryTypes (param 44)"""
    # Telemetry is now auto-selected by RxType: CRSF -> CRSF telemetry (no
    # entry here), CPPM -> D8 in fixed DJT format (iNavLUA-over-D8 retired).
    # This enum is a reserved param slot only, kept for .af/flash index
    # stability. UAVX_DJT/INAV_LUA are always D8; NoTelemetry=2 is the fallback.
    eUAVXDJTTelemetry = 0
    eINavLUATelemetry = 1
    eNoTelemetry = 2
    eU4Telemetry = 3
    eU5Telemetry = 4
    eU6Telemetry = 5
    eU7Telemetry = 6
    eU8Telemetry = 7


# ============================================================================
# RC Controls (from params.h RCControls enum)
# ============================================================================
class RCControl(IntEnum):
    """RC channel functions - maps to parameter values"""
    eThrottleRC = 0
    eRollRC = 1
    ePitchRC = 2
    eYawRC = 3
    eArmingRC = 4
    eAttitudeModeRC = 5
    eNavModeRC = 6
    ePassThruRC = 7
    eDiveRC = 8
    eAux2ServoRC = 9
    eTransitionRC = 10
    eAux1CamPitchRC = 11
    eNullRC = 12


# Per-logical-channel RC values in microseconds, mirroring the FC tables in
# UAVXArmQ/src/rc.c: cDefault[] (the value an absent receiver channel holds) and
# cFS[] (the signal-loss failsafe). Indexed by RCControl order; the tail entries
# beyond eNullRC cover the FC's eAux2..eAux5 logicals that this enum stops short of.
RC_DEFAULT_US = (1000, 1500, 1500, 1500, 1000, 1000, 1000, 1000,
                 1000, 1000, 1500, 1500, 1000, 1000, 1000, 1000)
RC_FAILSAFE_US = (1000, 1500, 1500, 1500, 1000, 1000, 2000, 1000,
                  1000, 1000, 1500, 1500, 1000, 1000, 1000, 1000)


# ============================================================================
# Serial port selectors (from harness.h SerialPortSelectors)
# ============================================================================
class SerialPort(IntEnum):
    USB = 0
    USART1 = 1
    USART2 = 2
    USART3 = 3
    UART4 = 4
    UART5 = 5


# ============================================================================
# Airframe Types (from params.h AFs enum)
# ============================================================================
class AirframeType(IntEnum):
    """Airframe types - matches params.h AFs"""
    eTriAF = 0
    eTriCoaxAF = 1          # Y6
    eVTailAF = 2
    eQuadAF = 3
    eQuadXAF = 4
    eQuadCoaxAF = 5         # OctoCoax
    eQuadCoaxXAF = 6
    eHexAF = 7
    eHexXAF = 8
    eOctAF = 9
    eOctXAF = 10
    eHeli90AF = 11
    eBiAF = 12
    eElevonAF = 13
    eDeltaAF = 14
    eAileronAF = 15
    eAileronSpoilerFlapsAF = 16
    eAileronVTailAF = 17
    eRudderElevatorAF = 18
    eDifferentialTwinAF = 19
    eVTOLAF = 20
    eVTOL2AF = 21
    eTrackedAF = 22
    eFourWheelAF = 23
    eTwoWheelAF = 24
    eInstrumentation = 25
    eAFUnknown = 26


# ============================================================================
# Airframe Category (single authority — mirror of FC ClassifyAFType())
# ============================================================================
# params.h AirframeCategory enum (eCatMr..eCatLand) and ClassifyAFType() are
# the ORIGINAL truth on the FC.  Every GCS Python consumer of the AF->category
# mapping MUST use AIRFRAME_CATEGORY / category_of() below instead of defining
# its own map — drift between mirrors already silently misclassified
# eAileronVTailAF as a multirotor in the sim (test_pid_sim AF_CATEGORY omitted
# it).  Anything not listed here falls to eCatMr by construction (the FC's
# else branch).
class AirframeCategory(IntEnum):
    """Matches params.h AirframeCategory enum."""
    eCatMr = 0   # multirotor
    eCatFw = 1   # fixed wing
    eCatVtol = 2 # VTOL / quadplane
    eCatLand = 3 # ground vehicles


# AF type -> category, exactly mirroring FC ClassifyAFType() (params.c).
AIRFRAME_CATEGORY = {
    AirframeType.eElevonAF: AirframeCategory.eCatFw,
    AirframeType.eDeltaAF: AirframeCategory.eCatFw,
    AirframeType.eAileronAF: AirframeCategory.eCatFw,
    AirframeType.eAileronSpoilerFlapsAF: AirframeCategory.eCatFw,
    AirframeType.eAileronVTailAF: AirframeCategory.eCatFw,
    AirframeType.eRudderElevatorAF: AirframeCategory.eCatFw,
    AirframeType.eVTOLAF: AirframeCategory.eCatVtol,
    AirframeType.eVTOL2AF: AirframeCategory.eCatVtol,
    AirframeType.eTrackedAF: AirframeCategory.eCatLand,
    AirframeType.eFourWheelAF: AirframeCategory.eCatLand,
    AirframeType.eTwoWheelAF: AirframeCategory.eCatLand,
}


def category_of(af_type):
    """Return the AirframeCategory for an AF (enum value or int).

    Mirror of FC ClassifyAFType() in params.c — anything unknown/illegal is
    eCatMr (the FC else branch), never an exception.
    """
    try:
        af = AirframeType(af_type)
    except (ValueError, TypeError):
        return AirframeCategory.eCatMr
    return AIRFRAME_CATEGORY.get(af, AirframeCategory.eCatMr)


# ============================================================================
# Preflight Terms (from alarms.h PfTerms enum)
# ============================================================================
# Bit order is a WIRE CONTRACT: it rides in byte 1 of the tag-70 breadcrumb.
# A bit set means that term is BLOCKING preflight. Mirrored from alarms.h;
# check_boot_steps.py asserts FC/GCS parity.
class PfTerms(IntEnum):
    ePfTSignal = 0
    ePfTRCMap = 1
    ePfTRCStart = 2
    ePfTArmed = 3
    ePfTThrottle = 4
    ePfTNavSw = 5
    ePfTIMU = 6
    ePfTAccCal = 7
    ePfTBaro = 8
    ePfTMag = 9
    ePfTBatt = 10
    ePfTGPSUnsupported = 11
    ePfTCount = 12


# ============================================================================
# ESC Types (from params.h)
# ============================================================================
class ESCType(IntEnum):
    """Drive / ESC types"""
    eESCPWM = 0
    eDCMotors = 1
    eMotorsOff = 2


# ============================================================================
# Rx Types (from params.h RxTypes enum)
# ============================================================================
class RxType(IntEnum):
    """Receiver types"""
    eCPPMRx = 0
    eFutabaSBusRx = 1
    eSpektrum1024Rx = 2
    eSpektrum2048Rx = 3
    eCRSFRx = 4          # CRSF/ExpressLRS
    eUnknownRx = 5
    eFutabaSBus8Rx = 6   # SBus wire format, first 8 channels only


# ============================================================================
# Arming Modes (from params.h ArmingModes enum)
# ============================================================================
class ArmingMode(IntEnum):
    """Arming modes"""
    eTxArming = 0
    eSwitchArming = 1
    eUnusedArming2 = 2
    eUnusedArming3 = 3


# ============================================================================
# GPS Protocols
# ============================================================================
class GPSProtocol(IntEnum):
    """GPS protocol types"""
    U_BLOX_M8 = 0
    U_BLOX_LEGACY = 1
    U_BLOX = 2
    NO_GPS = 3


# ============================================================================
# Rangefinder Types (from params.h RFs enum)
# ============================================================================
class RangefinderType(IntEnum):
    """Rangefinder types"""
    eMaxSonarcm = 0
    eSRFI2Ccm = 1
    eMaxSonarI2Ccm = 2
    eSharpIRGP2Y0A02YK = 3
    eSharpIRGP2Y0A710K = 4
    eNoRF = 5


# ============================================================================
# Airspeed Sensor Types (from params.h ASSensorTypes enum)
# ============================================================================
class AirspeedSensorType(IntEnum):
    """Airspeed sensor types"""
    eMS4525D0I2C = 0
    eMPXV7002DPAnalog = 1
    eASThermopileAnalog = 2
    eASGPSDerived = 3
    eNoAS = 4


# ============================================================================
# IMU Filter Types
# ============================================================================
class IMUFilterType(IntEnum):
    """IMU filter types"""
    eLP2Filt = 0
    eHDLPFilt = 1
    eF1 = 2
    eF2 = 3
    eF3 = 4
    eF4 = 5


# ============================================================================
# Flight States (from protocol_constants.py)
# ============================================================================
class FlightState(IntEnum):
    """Flight state machine states"""
    eStarting = 0
    eWarmup = 1
    eLanding = 2
    eLanded = 3
    eShutdown = 4
    eInFlight = 5
    eIREmulateUNUSED = 6
    ePreflight = 7
    ePreflightOK = 8
    eThrottleOpenCheck = 9
    eErectingGyros = 10
    eMonitorInstruments = 11
    eWaitGPSFix = 12
    eBootStepBase = 13
    eStepSerial = 14
    eStepTarget = 15
    eStepDrives = 16
    eStepRC = 17
    eStepBuses = 18
    eStepAnalog = 19
    eStepOLED = 20
    eStepBattery = 21
    eStepLEDs = 22
    eStepIMU = 23
    eStepMag = 24
    eStepMadgwick = 25
    eStepAlt = 26
    eStepNVMem = 27
    eStepTemp = 28
    eStepCtrl = 29
    eStepNav = 30
    eStepEmu = 31
    eStepSPI = 32
    eStepInertFlt = 33
    eStepIMUDrv = 34
    eStepBaro = 35
    eStepBaroDrv = 36
    eStepGPS = 37
    eStepIdentify = 38

    eUnknownFlightState = 39

    # Main-loop liveness breadcrumbs. Deliberately parked ABOVE eUnknownFlightState
    # at explicit values: nothing existing renumbers, and because these are
    # explicit the auto-numbered eStep* run above cannot collide with them.
    eLivePreflight = 60
    eLivePreflightOK = 61
    eLiveStarting = 62
    eLiveErectingGyros = 63
    eLiveWarmup = 64
    eLiveMonitorInstruments = 65
    eLiveWaitGPSFix = 66
    eLiveThrottleOpenCheck = 67
    eLiveLanded = 68
    eLiveLanding = 69
    eLiveShutdown = 70
    @classmethod
    def get_name(cls, state: int) -> str:
        names = {
            cls.eStarting: "Starting",
            cls.eWarmup: "Warmup",
            cls.eLanding: "Landing",
            cls.eLanded: "Landed",
            cls.eShutdown: "Shutdown",
            cls.eInFlight: "Flying",
            cls.eIREmulateUNUSED: "IREmulate",
            cls.ePreflight: "Preflight",
            cls.ePreflightOK: "Preflight OK",
            cls.eThrottleOpenCheck: "Throttle",
            cls.eErectingGyros: "Erect Gyros",
            cls.eMonitorInstruments: "Instrumentation",
            cls.eWaitGPSFix: "Wait GPS Fix",
            cls.eStepSerial: "Init Serial",
            cls.eStepTarget: "Init Target",
            cls.eStepDrives: "Init Drives",
            cls.eStepRC: "Init RC",
            cls.eStepBuses: "Init Buses",
            cls.eStepAnalog: "Init Analog",
            cls.eStepOLED: "Init OLED",
            cls.eStepBattery: "Init Battery",
            cls.eStepLEDs: "Init LEDs",
            cls.eStepIMU: "Init IMU",
            cls.eStepMag: "Init Mag",
            cls.eStepMadgwick: "Init Madgwick",
            cls.eStepAlt: "Init Alt",
            cls.eStepNVMem: "Init NVMem",
            cls.eStepTemp: "Init Temp",
            cls.eStepCtrl: "Init Ctrl",
            cls.eStepNav: "Init Nav",
            cls.eStepEmu: "Init Emu",
            cls.eStepSPI: "Init SPI",
            cls.eStepInertFlt: "Init Filt",
            cls.eStepIMUDrv: "Init IMU Drv",
            cls.eStepBaro: "Init Baro",
            cls.eStepBaroDrv: "Init Baro Drv",
            cls.eStepGPS: "Init GPS Drv",
            cls.eStepIdentify: "Init Identify",
            cls.eLivePreflight: "Live Preflight",
            cls.eLivePreflightOK: "Live Preflight OK",
            cls.eLiveStarting: "Live Starting",
            cls.eLiveErectingGyros: "Live Erect Gyros",
            cls.eLiveWarmup: "Live Warmup",
            cls.eLiveMonitorInstruments: "Live Monitor Instr",
            cls.eLiveWaitGPSFix: "Live Wait GPS Fix",
            cls.eLiveThrottleOpenCheck: "Live Throttle Chk",
            cls.eLiveLanded: "Live Landed",
            cls.eLiveLanding: "Live Landing",
            cls.eLiveShutdown: "Live Shutdown",
            cls.eUnknownFlightState: "Unknown",
        }
        return names.get(state, f"Unknown({state})")

    @classmethod
    def get_mnemonic(cls, state: int) -> str:
        """Short code per state (2-6 chars), for logs and compact columns.

        Mirrors get_name()'s shape so the two can be swapped freely. Not used by
        any display - call it explicitly. The eLive* codes carry an "L." prefix
        because they sit next to the eStep* codes on the wire and would otherwise
        be indistinguishable from them.
        """
        codes = {
            cls.eStarting: "STG",
            cls.eWarmup: "WRM",
            cls.eLanding: "LNG",
            cls.eLanded: "LND",
            cls.eShutdown: "SHT",
            cls.eInFlight: "FLY",
            cls.eIREmulateUNUSED: "---",
            cls.ePreflight: "PF",
            cls.ePreflightOK: "PFOK",
            cls.eThrottleOpenCheck: "THR",
            cls.eErectingGyros: "GYR",
            cls.eMonitorInstruments: "MON",
            cls.eWaitGPSFix: "WGPS",
            cls.eStepSerial: "SER",
            cls.eStepTarget: "TGT",
            cls.eStepDrives: "DRV",
            cls.eStepRC: "RC",
            cls.eStepBuses: "BUS",
            cls.eStepAnalog: "ANL",
            cls.eStepOLED: "OLD",
            cls.eStepBattery: "BAT",
            cls.eStepLEDs: "LED",
            cls.eStepIMU: "IMU",
            cls.eStepMag: "MAG",
            cls.eStepMadgwick: "MDG",
            cls.eStepAlt: "ALT",
            cls.eStepNVMem: "NVM",
            cls.eStepTemp: "TMP",
            cls.eStepCtrl: "CTL",
            cls.eStepNav: "NAV",
            cls.eStepEmu: "EMU",
            cls.eStepSPI: "SPI",
            cls.eStepInertFlt: "IFL",
            cls.eStepIMUDrv: "IDV",
            cls.eStepBaro: "BAR",
            cls.eStepBaroDrv: "BDV",
            cls.eStepGPS: "GDR",
            cls.eStepIdentify: "IDN",
            cls.eLivePreflight: "L.PF",
            cls.eLivePreflightOK: "L.PFOK",
            cls.eLiveStarting: "L.STG",
            cls.eLiveErectingGyros: "L.GYR",
            cls.eLiveWarmup: "L.WRM",
            cls.eLiveMonitorInstruments: "L.MON",
            cls.eLiveWaitGPSFix: "L.WGPS",
            cls.eLiveThrottleOpenCheck: "L.THR",
            cls.eLiveLanded: "L.LND",
            cls.eLiveLanding: "L.LNG",
            cls.eLiveShutdown: "L.SHT",
            cls.eUnknownFlightState: "???",
        }
        return codes.get(state, f"?{state}")


# ============================================================================
# Nav States (from protocol_constants.py)
# ============================================================================
class NavState(IntEnum):
    """Navigation state machine states.

    Mirror of FC ``enum NavStates`` (UAVXArmQ/src/auto.h) — update
    together when the FC adds a state (e.g. escape/departure
    states, Greg 2026-12-13). Unmapped values display as Unknown(n).
    """
    eHoldingStation = 0
    eReturningHome = 1
    eAtHome = 2
    eDescending = 3
    eTouchdown = 4
    eTransiting = 5
    eLoitering = 6
    eOrbitingPOI = 7
    ePerching = 8
    eTakeoff = 9
    ePIC = 10
    eAcquiringAltitude = 11
    eUsingThermal = 12
    eUsingRidge = 13
    eUsingWave = 14
    eBoostClimb = 15
    eAltitudeLimiting = 16
    eJustGliding = 17
    eWPAltFail = 18
    eWPProximityFail = 19
    eEscaping = 20

    @classmethod
    def get_name(cls, state: int) -> str:
        names = {
            cls.eHoldingStation: "Holding",
            cls.eReturningHome: "Returning",
            cls.eAtHome: "@Home",
            cls.eDescending: "Descending",
            cls.eTouchdown: "Touchdown",
            cls.eTransiting: "Transiting",
            cls.eLoitering: "Loitering",
            cls.eOrbitingPOI: "Orbiting",
            cls.ePerching: "Perching",
            cls.eTakeoff: "Takeoff",
            cls.ePIC: "PIC",
            cls.eAcquiringAltitude: "Acquire Alt",
            cls.eUsingThermal: "Thermal",
            cls.eUsingRidge: "Ridge",
            cls.eUsingWave: "Wave",
            cls.eBoostClimb: "Boost",
            cls.eAltitudeLimiting: "Alt Lim",
            cls.eJustGliding: "Gliding",
            cls.eWPAltFail: "ALTFAIL",
            cls.eWPProximityFail: "PROXFAIL",
            cls.eEscaping: "Escape"
        }
        return names.get(state, f"Unknown({state})")


# ============================================================================
# Config Bit Masks (from params.h)
# ============================================================================
class Config1Bits(IntFlag):
    """Config1 bit masks - matches params.h Config1"""
    # bit 0 — SlopeSoar: SET = slope-soaring sortie (config tells the FC
    # slope, not thermal; Greg 2026-12-12, no extra switch). CLEAR =
    # thermal soaring. Default by AFType in the canonical .af files:
    # eElevonAF/eDeltaAF (flying wings) set, eRudderElevatorAF /
    # eAileronSpoilerFlapsAF (rudder-elevator, spoileron) clear.
    eSlopeSoar = 0x01
    eUnused1_0 = eSlopeSoar        # legacy name
    eUseInvertMag = eSlopeSoar     # legacy .af token — do not re-use
    eUseRTHDescend = 0x02          # bit 1
    eEmulationEnable = 0x08         # bit 3
    eUseAltHoldAlarm = 0x10       # bit 4
    eUseOffsetHome = 0x20          # bit 5
    eYawClamp = 0x80              # bit 7 — MR only: clamp yaw differential to throttle headroom
    eEnforceDriveSymmetry = eYawClamp  # legacy .af token — do not re-use

    # bit 6 — Batt I/V: battery current/voltage sensing is fitted. SET by
    #   default; when clear the FC forces F.LowBatt false, reports 0 V and 0 A,
    #   skips the current/voltage sampling and the voltage feedforward, so a
    #   board with no sensors neither alarms nor divides by a floating reading.
    #   Legacy aliases kept so older .af files still load.
    eUseBattIV = 0x40
    eUseBattVolts = eUseBattIV   # legacy .af token — do not re-use
    eUnused1_6 = eUseBattIV
    eTestMission = eUnused1_6      # legacy .af token — do not re-use

    # bit 2 — Use Mag. When clear, magnetometer is completely out of the
    # picture (no fusion, no calibration requirement, no preflight block).
    # When set and a mag is fitted, presence+calibration decide fusion.
    eUseMag = 0x04
    eUnused1_2 = eUseMag            # legacy name
    eUsingMag = eUseMag            # legacy .af token — do not re-use

    # Default Config1 = FC DEFAULT_CONFIG1 (params.c): RTHDescend|AltHoldAlarm|UseMag|BattIV.
    DEFAULT = eUseRTHDescend | eUseAltHoldAlarm | eUseMag | eUseBattIV


class Config2Bits(IntFlag):
    """Config2 bit masks - matches params.h Config2"""
    eUseBatteryComp = 0x01         # bit 0
    eUnused2_1 = 0x02              # bit 1 — FREE (was eUseFastStart). FastStart only
                                   # existed to skip the gyro grab, because a grab
                                   # that could never succeed left the aircraft
                                   # unarmable. The grab now always runs and always
                                   # proceeds, falling back on the stored (and
                                   # temperature-corrected) bias; a never-calibrated
                                   # FC is blocked from arming by the FC instead.
                                   # Available for a future feature.
    eUseFastStart = eUnused2_1     # legacy .af token — do not re-use
    eUnused2_2 = 0x04              # bit 2 — FREE (was UseESCProg). ESC-Prog is now
                                   # runtime-triggered via the GCS ESC button (miscESCProg),
                                   # so it needs no config bit. Available for a future feature.
    eUseGPS = 0x08                 # bit 3 — SET = require a GPS lock before
                                   # launch. Receiver use is still autodetected;
                                   # this bit only withdraws permission to fly
                                   # without a fix. Clearing it is a conscious
                                   # act for a GPS-less airframe.
    eUnused2_3 = eUseGPS           # legacy .af token — do not re-use
    ePropsInwards = 0x10           # bit 4 — SET = front two props rotate INWARDS (usual convention)
    eUseTurnToWP = 0x20           # bit 5
    eUseNavBeep = 0x40             # bit 6
    eUnused2_7 = 0x80              # bit 7 — FREE. Available for a future feature.

    # Default Config2 = FC DEFAULT_CONFIG2 (params.c): BattComp|GPS|NavBeep
    DEFAULT = eUseBatteryComp | eUseGPS | eUseNavBeep


# ============================================================================
# Failsafe Action Enum (from params.h FailsafeActions)
# ============================================================================
class FailsafeAction(IntEnum):
    """Failsafe action on RC loss"""
    eFsRth = 0
    eFsLand = 1
    eFsMotorsOff = 2


# ============================================================================
# Flag Bit Positions (from main_window.py FLAG_* constants)
# ============================================================================
class FlagBits(IntEnum):
    """Flight flag bit positions"""
    ALT_HOLD = 0
    GPS_ALT = 1
    VRS = 2
    LAND_SW = 3
    LEVEL = 4
    LOW_BATT = 5
    GPS_OK = 6
    ORIGIN = 7
    BARO_FAIL = 8
    IMU_FAIL = 9
    MAG_FAIL = 10
    GPS_FAIL = 11
    ATT_HOLD = 12
    THR_MOVE = 13
    HOLDING_ALT = 14
    NAV = 15
    RTH = 16
    WP_ACH = 17
    WP_CENT = 18
    ORBIT = 19
    AUTO_LAND = 20
    BARO = 21
    RF = 22
    USE_RF = 23
    POI = 24
    PASS_THRU = 25
    ANGLE = 26
    EMUL = 27
    OFFSET = 28
    ARMED = 29
    ACC_Z_BUMP = 30
    DC_MOTORS = 31
    SAT = 32
    DUMP_BB = 33
    CONFIG_UNCOMMITTED = 34
    SIGNAL = 35
    WP_NAV = 36
    IMU = 37
    MAG = 38
    ARMED_2 = 39
    FIXED_WING = 40
    THR_OPEN = 41
    MAG_CAL = 42
    RC_MAP_FAIL = 43
    NEW_ALT = 44
    IMU_CAL = 45
    FENCE_ALARM = 46


# ============================================================================
# Parameter Indices (from params.h Params enum)
# ============================================================================
class ParamIndex(IntEnum):
    """Parameter indices - matches params.h Params enum exactly"""
    ROLL_RATE_KP = 0           # 01
    ALT_POS_KI = 1             # 02
    ROLL_ANGLE_Q_KP = 2          # 03
    ARMING_MODE = 3            # 04
    ROLL_ANGLE_Q_INT_LIMIT = 4   # 05
    PITCH_RATE_KP = 5          # 06
    ALT_POS_KP = 6             # 07
    PITCH_ANGLE_Q_KP = 7         # 08
    RF_SENSOR_TYPE = 8         # 09
    PITCH_ANGLE_Q_INT_LIMIT = 9  # 10
    YAW_RATE_KP = 10           # 11
    ROLL_RATE_KD = 11          # 12
    IMU_FILT_TYPE = 12         # 13
    UNUSED_14 = 13            # 14 (was BB_LOG_TYPE; black-box removed 2026-11-19)
    RX_TYPE = 14               # 15
    CONFIG1_BITS = 15          # 16
    RX_THROTTLE_CH = 16        # 17
    LOW_VOLT_THRES = 17        # 18
    ROLL_CAM_KP = 18           # 19
    UNUSED_20 = 19            # 20 — was EST_CRUISE_THR (moved to Config.CruiseThrottleFF)
    STICK_HYSTERESIS = 20      # 21
    FW_CLIMB_THROTTLE = 21     # 22
    PERCENT_IDLE_THR = 22      # 23
    ROLL_ANGLE_Q_KI = 23         # 24
    PITCH_ANGLE_Q_KI = 24        # 25
    PITCH_CAM_KP = 25          # 26
    SERVO_LPF_HZ = 26          # 27
    PITCH_RATE_KD = 27         # 28
    NAV_VEL_KP = 28            # 29
    ALT_ROC_KD = 29            # 30
    HORIZON = 30               # 31
    MADGWICK_KP_MAG = 31       # 32
    NAV_RTH_ALT = 32           # 33
    NAV_MAG_VAR = 33           # 34
    UNUSED_SENSOR_HINT = 34    # 35
    ESC_TYPE = 35              # 36
    UNUSED_37 = 36             # 37
    RX_ROLL_CH = 37            # 38
    MADGWICK_KP_ACC = 38       # 39
    ROLL_CAM_TRIM = 39         # 40
    NAV_MAX_VELOCITY = 40      # 41
    RX_PITCH_CH = 41           # 42
    RX_YAW_CH = 42             # 43
    AF_TYPE = 43               # 44
    TELEMETRY_TYPE = 44        # 45
    MAX_DESCENT_RATE_MP_S = 45  # 46
    DESCENT_DELAY_S = 46       # 47
    GYRO_LPF_SEL = 47          # 48
    NAV_CROSS_TRACK_KP = 48    # 49
    RX_GEAR_CH = 49            # 50
    RX_AUX1_CH = 50            # 51 - RCMap1
    SERVO_SENSE = 51           # 52 - RCMap2
    ACC_CONF_SD = 52           # 53
    BATTERY_CAPACITY = 53      # 54 (0.1 AH)
    RX_AUX2_CH = 54            # 55 - RCMap3
    RX_AUX3_CH = 55            # 56 - RCMap4
    NAV_POS_KP = 56            # 57
    UNUSED_58 = 57             # 58
    BALANCE = 58               # 59
    RX_AUX4_CH = 59            # 60 - RCMap5
    NAV_POS_KI = 60            # 61
    UNUSED_GPS_PROTOCOL = 61   # 62 (auto-detected)
    NAV_POS_INT_LIM = 62       # 63
    MAX_YAW_RATE = 63          # 64
    FW_ROLL_PITCH_FF = 64      # 65
    FW_PITCH_THROTTLE_FF = 65  # 66
    UNUSED_67 = 66  # 67 — was PolarK; now a GCS-derived Config field (tag 61)
    FW_THR_CUT = 67            # 68 — FW throttle-cut threshold (below: snap to 0; see control.c ShapeFWThrottle)
    NAV_MAX_ANGLE = 68         # 69
    FW_SPOILER_DECAY_PERCENT_PS = 69  # 70
    FW_AILERON_DIFFERENTIAL = 70       # 71
    AS_SENSOR_TYPE = 71        # 72
    UNUSED_73 = 72            # 73 — was KFAccUBiasVar (tracked live in state.c)
    CONFIG2_BITS = 73          # 74
    MAX_PITCH_ANGLE = 74       # 75
    FW_ROLL_AUTHORITY = 75    # 76 — stabilised FW roll output scale (was QUAT_GAIN)
    MAX_ROLL_ANGLE = 76        # 77
    YAW_LPF_HZ = 77            # 78
    NAV_HEADING_TURNOUT = 78   # 79
    ALT_HOLD_THR_COMP_DECAY_PERCENT_PS = 79  # 80
    YAW_SYMMETRY_FACTOR = 80       # 81
    UNUSED_82 = 81             # 82
    MAX_ROLL_RATE = 82         # 83
    MAX_PITCH_RATE = 83        # 84
    CURRENT_SCALE = 84          # 85
    VOLT_SCALE = 85             # 86
    FW_AILERON_RUDDER_MIX = 86 # 87
    FW_ALT_SPOILER_FF = 87     # 88
    MAX_HEADING_RATE = 88  # 89
    ACC_LPF_SEL = 89           # 90
    YAW_RATE_KD = 90           # 91
    UNUSED_92 = 91             # 92
    UNUSED_93 = 92             # 93
    RX_AUX5_CH = 93            # 94 - RCMap6
    RX_AUX6_CH = 94            # 95 - RCMap7
    RX_AUX7_CH = 95            # 96 - RCMap8
    YAW_ANGLE_Q_KP = 96          # 97
    YAW_ANGLE_Q_KI = 97          # 98
    YAW_ANGLE_Q_INT_LIMIT = 98   # 99
    ALT_POS_INT_LIMIT = 99     # 100
    MOTOR_STOP_SEL = 100       # 101
    ALT_ROC_KI = 101           # 102
    ALT_THROTTLE_COMP_LIMIT = 102  # 103
    VRS_ROC = 103     # 104
    UNUSED_105 = 104           # 105
    AH_ROC_WINDOW_MPS = 105    # 106
    NAV_PROX_ALT_M = 106       # 107
    NAV_PROX_RADIUS_M = 107    # 108
    UNUSED_109 = 108           # 109
    OFFSET_HOME_DISTANCE_M = 109  # 110 — FW offset-home capture distance (m)
    UNUSED_111 = 110          # 111 — was KFBaroVar (tracked live in state.c)
    UNUSED_112 = 111         # 112 — was KFAccUVar (tracked live in state.c)
    FW_THR_RAMP_PS = 112      # 113 — FW throttle re-open slew limit (%/s)
    FW_THR_HYST_BAND = 113    # 114 — FW throttle-cut re-open hysteresis band
    AH_THROTTLE_MOVING_TRIGGER = 114   # 115
    NAV_FENCE_RADIUS_M = 115   # 116
    DIVE_RECOVER_ALT = 116     # 117 — auto pull-out altitude AGL (m)
    FAILSAFE_ACTION = 117          # 118
    FAILSAFE_DELAY = 118          # 119 — failsafe trigger delay (seconds)
    BATTERY_ALARM_PCT = 119       # 120
    ALT_ROC_KP = 120              # 121
    MAX_CLIMB_RATE_MP_S = 121   # 122 — vertical-profile ascent shaping rate (m/s)
    RUDDER_MOTOR_FF = 122          # 123
    SPIRAL_DESCENT_BAND_M = 123      # 124 — residual altitude (m) that triggers MR spiral-orbit descent
    FW_PITCH_AUTHORITY = 124  # 125 — stabilised FW pitch output scale (was FS_CONFIG_BITS)
    UNUSED_126 = 125   # slot retained: trace capture selector removed 2026-11-19
    FW_YAW_AUTHORITY = 126  # 127 — stabilised FW yaw output scale
    POWER_RESET_CAUSE = 127


# ============================================================================
# RC Map Constants
# ============================================================================
# RC Map indices (the parameters that define RC channel mapping)
RC_MAP_INDICES = [
    ParamIndex.RX_AUX1_CH,    # 50 - RCMap1 (Throttle)
    ParamIndex.SERVO_SENSE,   # 51 - RCMap2 (Roll)
    ParamIndex.RX_AUX3_CH,    # 55 - RCMap3 (Pitch)
    ParamIndex.NAV_POS_KP,    # 56 - RCMap4 (Yaw)
    ParamIndex.NAV_POS_KI,    # 60 - RCMap5 (Gear)
    ParamIndex.RX_AUX6_CH,    # 94 - RCMap6 (Aux1)
    ParamIndex.RX_AUX7_CH,    # 95 - RCMap7 (Aux2)
    ParamIndex.YAW_ANGLE_Q_KP,  # 96 - RCMap8 (Aux3)
]

# Expected RC Map values (0-7 in order, matching RCControl enum)
RC_MAP_EXPECTED = [
    RCControl.eThrottleRC,
    RCControl.eRollRC,
    RCControl.ePitchRC,
    RCControl.eYawRC,
    RCControl.eArmingRC,
    RCControl.eAttitudeModeRC,
    RCControl.eNavModeRC,
    RCControl.ePassThruRC,
]

# RC Mapping: param index -> function name (for display)
RC_MAPPING_NAMES = {
    ParamIndex.RX_THROTTLE_CH: "Thr",
    ParamIndex.RX_ROLL_CH: "Roll",
    ParamIndex.RX_PITCH_CH: "Pitch",
    ParamIndex.RX_YAW_CH: "Yaw",
    ParamIndex.RX_GEAR_CH: "NavMode",
    ParamIndex.RX_AUX1_CH: "AttMode",
    ParamIndex.RX_AUX2_CH: "Arming",
    ParamIndex.RX_AUX3_CH: "CamPitch",
    ParamIndex.RX_AUX4_CH: "Aux2",
    ParamIndex.RX_AUX5_CH: "Aux5",
    ParamIndex.RX_AUX6_CH: "Aux6",
    ParamIndex.RX_AUX7_CH: "Aux7",
}


# ============================================================================
# Helper Functions
# ============================================================================
def get_param_name(index: int) -> str:
    """Get parameter name from index"""
    try:
        return ParamIndex(index).name
    except ValueError:
        return f"UNKNOWN_{index}"


def get_packet_name(tag: int) -> str:
    """Get packet name from tag"""
    try:
        return PacketTag(tag).name
    except ValueError:
        return f"UNKNOWN_{tag}"


def get_airframe_name(af_type: int) -> str:
    """Get airframe name from type"""
    try:
        return AirframeType(af_type).name
    except ValueError:
        return f"UNKNOWN_{af_type}"


# ============================================================================
# Type Mapping Dictionaries (for UI display)
# ============================================================================
AIRFRAME_NAMES = {
    AirframeType.eTriAF: "Tricopter",
    AirframeType.eTriCoaxAF: "CoaxTri Y6",
    AirframeType.eVTailAF: "VTail Y4",
    AirframeType.eQuadAF: "Quadcopter",
    AirframeType.eQuadXAF: "X Quadcopter",
    AirframeType.eQuadCoaxAF: "Coax Quad",
    AirframeType.eQuadCoaxXAF: "X Coax Quad",
    AirframeType.eHexAF: "Hexacopter",
    AirframeType.eHexXAF: "X Hexacopter",
    AirframeType.eOctAF: "Octocopter",
    AirframeType.eOctXAF: "X Octocopter",
    AirframeType.eHeli90AF: "Heli90",
    AirframeType.eBiAF: "Heli120",
    AirframeType.eElevonAF: "Elevon",
    AirframeType.eDeltaAF: "Delta",
    AirframeType.eAileronAF: "Aileron",
    AirframeType.eAileronSpoilerFlapsAF: "Spoilerons",
    AirframeType.eAileronVTailAF: "VTail",
    AirframeType.eRudderElevatorAF: "Rudder Elevator",
    AirframeType.eDifferentialTwinAF: "Differential Twin",
    AirframeType.eVTOLAF: "VTOL",
    AirframeType.eVTOL2AF: "VTOL2",
    AirframeType.eTrackedAF: "Tracked",
    AirframeType.eFourWheelAF: "Four Wheel",
    AirframeType.eTwoWheelAF: "Two Wheel",
    AirframeType.eInstrumentation: "Instrumentation",
    AirframeType.eAFUnknown: "Unknown Aircraft",
}

# Airframe types marked as redacted (legacy/rarely used) — matches FC RedactedAF[28]
REDACTED_AIRFRAMES = frozenset({
    AirframeType.eTriAF,              # 0
    AirframeType.eTriCoaxAF,         # 1
    AirframeType.eVTailAF,            # 2
    AirframeType.eQuadAF,             # 3
    AirframeType.eQuadCoaxAF,        # 5
    AirframeType.eQuadCoaxXAF,      # 6
    AirframeType.eHexAF,              # 7
    AirframeType.eOctAF,              # 9
    AirframeType.eHeli90AF,          # 11
    AirframeType.eBiAF,               # 12
    AirframeType.eAileronAF,          # 15
    AirframeType.eAileronVTailAF,    # 17
    AirframeType.eVTOLAF,             # 20
    AirframeType.eVTOL2AF,            # 21
    AirframeType.eFourWheelAF,       # 23
    AirframeType.eTwoWheelAF,        # 24
    AirframeType.eAFUnknown,          # 27
})

# Active airframe types (non-redacted) — for pulldown display
# Derived from REDACTED_AIRFRAMES — single source of truth
ACTIVE_AIRFRAMES = frozenset({
    af for af in AirframeType
    if af not in REDACTED_AIRFRAMES and af != AirframeType.eAFUnknown
})

# ALL selectable airframe types — exhaustive, name-sorted (single source for the
# GCS AF_TYPE combos). Includes REDACTED_AIRFRAMES members so that any value the
# FC or an .af file can legitimately produce resolves via findData() — e.g.
# generic/SkySurfer_Bixler.af uses eAileronAF (15), which is in REDACTED but
# MUST round-trip. Without the full set, a load/readback whose findData() misses
# fell back to treating the raw value as a positional index, landing on the
# WRONG airframe (FW -> X Quadcopter, Elevon -> Delta). eAFUnknown stays out.
ALL_AIRFRAMES = tuple(sorted(
    (af for af in AirframeType if af != AirframeType.eAFUnknown),
    key=lambda x: AIRFRAME_NAMES[x].lower(),
))

ESC_TYPE_NAMES = {
    ESCType.eESCPWM: "FastPWM",
    ESCType.eDCMotors: "DCMotors",
    ESCType.eMotorsOff: "MotorsOff",
}

RX_TYPE_NAMES = {
    RxType.eCPPMRx: "CPPM",
    RxType.eFutabaSBusRx: "SBus",
    RxType.eSpektrum1024Rx: "Spektrum 1024",
    RxType.eSpektrum2048Rx: "Spektrum 2048",
    RxType.eCRSFRx: "CRSF/ELRS",
    RxType.eUnknownRx: "Unknown Rx",
    RxType.eFutabaSBus8Rx: "SBus 8ch",
}

ARMING_MODE_NAMES = {
    ArmingMode.eTxArming: "Tx Arming",
    ArmingMode.eSwitchArming: "Sw Arming",
    ArmingMode.eUnusedArming2: "u2",
    ArmingMode.eUnusedArming3: "u3",
}

TELEMETRY_TYPE_NAMES = {
    TelemetryType.eUAVXDJTTelemetry: "DJT Decoder",
    TelemetryType.eINavLUATelemetry: "LUA Script",
    TelemetryType.eNoTelemetry: "No Telemetry",
    TelemetryType.eU4Telemetry: "u4",
    TelemetryType.eU5Telemetry: "u5",
    TelemetryType.eU6Telemetry: "u6",
    TelemetryType.eU7Telemetry: "u7",
    TelemetryType.eU8Telemetry: "u8",
}

GPS_PROTOCOL_NAMES = {
    GPSProtocol.U_BLOX_M8: "u-blox M8",
    GPSProtocol.U_BLOX_LEGACY: "u-blox Legacy",
    GPSProtocol.U_BLOX: "u-blox",

    GPSProtocol.NO_GPS: "No GPS",
}

RF_TYPE_NAMES = {
    RangefinderType.eMaxSonarcm: "MaxSonar cm",
    RangefinderType.eSRFI2Ccm: "SRF I2C cm",
    RangefinderType.eMaxSonarI2Ccm: "MaxSonar I2C cm",
    RangefinderType.eSharpIRGP2Y0A02YK: "Sharp IR GP2Y0A02YK",
    RangefinderType.eSharpIRGP2Y0A710K: "Sharp IR GP2Y0A710K",
    RangefinderType.eNoRF: "No RF",
}

AS_SENSOR_TYPE_NAMES = {
    AirspeedSensorType.eMS4525D0I2C: "MPXV7002DP",
    AirspeedSensorType.eMPXV7002DPAnalog: "MS425D0 (I2C)",
    AirspeedSensorType.eASThermopileAnalog: "Thermopile",
    AirspeedSensorType.eASGPSDerived: "GPS Derived",
    AirspeedSensorType.eNoAS: "No Airspeed",
}

IMU_FILTER_NAMES = {
    IMUFilterType.eLP2Filt: "LPFilt",
    IMUFilterType.eHDLPFilt: "MPUFilt",
    IMUFilterType.eF1: "PT1Filt",
    IMUFilterType.eF2: "F3",
    IMUFilterType.eF3: "F4",
    IMUFilterType.eF4: "F5",
}

GYRO_LPF_NAMES = {
    0: "250",
    1: "184",
    2: "98",
    3: "41",
    4: "20",
    5: "10",
    6: "5",
}

ACC_LPF_NAMES = {
    0: "480",
    1: "184",
    2: "92",
    3: "41",
    4: "20",
    5: "10",
    6: "5",
}

MOTOR_STOP_NAMES = {
    0: "No Stop",
    1: "Contact Switch",
    2: "Descent Rate",
    3: "Accel Bump",
    4: "Rate + Bump",
}

FAILSAFE_ACTION_NAMES = {
    0: "RTH",
    1: "Land",
    2: "Motors Off",
}
