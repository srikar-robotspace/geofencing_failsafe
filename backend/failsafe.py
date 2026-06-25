import asyncio
from mavsdk.failure import FailureUnit, FailureType


class FailsafeBackend:
    """
    Four failsafe controls — rover-relevant only:

      1. RC Loss action          (NAV_RCL_ACT  / COM_RC_LOSS_T)  → PX4 param
      2. Data Link Loss action   (NAV_DLL_ACT  / COM_DL_LOSS_T)  → PX4 param
      3. Geofence Breach action  (GF_ACTION)                      → PX4 param
      4. Low Battery action      (COM_LOW_BAT_ACT)                → PX4 param

    Battery monitoring reads from DalyBMSReader (external RS485 BMS),
    NOT from PX4 telemetry — because your battery is not connected to PX4.

    RC / link watchdog still reads from telemetry (MAVLink heartbeat).
    """

    PARAM_MAP = {
        "rc_loss_action":        "NAV_RCL_ACT",     # 0 Disabled,1 Hold,2 Return,3 Terminate,4 Land
        "rc_loss_timeout":       "COM_RC_LOSS_T",   # seconds
        "datalink_loss_action":  "NAV_DLL_ACT",     # 0 Disabled,1 Hold,2 Return,3 Terminate,4 Land
        "datalink_loss_timeout": "COM_DL_LOSS_T",   # seconds
        "geofence_action":       "GF_ACTION",       # 0 None,1 Warn,2 Hold,3 Return,4 Terminate,5 Land
        "low_battery_action":    "COM_LOW_BAT_ACT", # 0 None,1 Warning,2 Return,3 Land
    }

    UNIT_MAP = {
        "GPS":            FailureUnit.SENSOR_GPS,
        "BATTERY":        FailureUnit.SYSTEM_BATTERY,
        "MOTOR":          FailureUnit.SYSTEM_MOTOR,
        "RC_SIGNAL":      FailureUnit.SYSTEM_RC_SIGNAL,
        "MAVLINK_SIGNAL": FailureUnit.SYSTEM_MAVLINK_SIGNAL,
    }

    TYPE_MAP = {
        "OK":           FailureType.OK,
        "OFF":          FailureType.OFF,
        "STUCK":        FailureType.STUCK,
        "INTERMITTENT": FailureType.INTERMITTENT,
    }

    def __init__(self, drone, telemetry, bms_reader=None):
        """
        :param drone:      mavsdk.System instance
        :param telemetry:  TelemetryBackend (for RC / link status)
        :param bms_reader: DalyBMSReader instance (for battery data)
                           Pass None if BMS is not connected yet —
                           battery watchdog will be skipped gracefully.
        """
        self.drone      = drone
        self.telemetry  = telemetry
        self.bms        = bms_reader      # DalyBMSReader — external Daly RS485 BMS
        self.log_queue  = []

        # ── Battery thresholds (read from Daly BMS SOC %) ────
        self.battery_warn_pct      = 20.0   # → yellow warning in panel
        self.battery_critical_pct  = 10.0   # → red critical in panel
        self.battery_warn_volt     = 48.0   # pack voltage warn  (tune to your pack)
        self.battery_critical_volt = 44.0   # pack voltage critical

        # ── Live watchdog state (read by failsafe_panel) ──────
        self.link_ok         = True
        self.rc_ok           = True

        # Battery state (sourced from Daly BMS)
        self.bms_connected   = False
        self.battery_soc     = 0.0    # %
        self.battery_voltage = 0.0    # V (pack total)
        self.battery_current = 0.0    # A
        self.battery_level   = "OK"   # "OK" | "WARN" | "CRITICAL"
        self.battery_errors  = []     # Daly BMS fault codes

        self.status = "OK"            # composite string for panel label

    # ─────────────────────────────────────────────────────────
    # 1. Write PX4 params (immediate, same as QGC Safety page)
    # ─────────────────────────────────────────────────────────

    async def apply_params(self, values: dict):
        try:
            for key, val in values.items():
                if key not in self.PARAM_MAP:
                    continue
                pname = self.PARAM_MAP[key]
                await self.drone.param.set_param_int(pname, int(val))
                self._log(f"Set {pname} = {val}")
            return True
        except Exception as e:
            self._log(f"Param set failed: {e}")
            return False

    # ─────────────────────────────────────────────────────────
    # 2. Ground-station watchdog
    # ─────────────────────────────────────────────────────────

    async def monitor(self):
        """Run forever as an asyncio task (started in dashboard)."""
        while True:
            problems = []

            # ── Telemetry / MAVLink link ──────────────────────
            self.link_ok = self.telemetry.connected
            if not self.link_ok:
                problems.append("NO TELEMETRY LINK")

            # ── RC link ───────────────────────────────────────
            self.rc_ok = self.telemetry.rc_available
            if self.telemetry.armed and not self.rc_ok:
                problems.append("NO RC LINK")

            # ── Daly BMS battery ──────────────────────────────
            if self.bms is not None:
                self._read_bms(problems)
            # If bms is None, battery section is simply skipped —
            # no crash, no false alerts.

            # ── Composite status ──────────────────────────────
            new_status = " | ".join(problems) if problems else "OK"
            if new_status != self.status:
                self._log(f"FAILSAFE STATUS: {new_status}")
            self.status = new_status

            await asyncio.sleep(1)

    def _read_bms(self, problems: list):
        """
        Pull values from DalyBMSReader._state (already updated by its
        background polling loop — no serial I/O here, just dict reads).
        """
        try:
            state = self.bms.state   # dict updated by DalyBMSReader._update_loop

            # Connection check — if voltage is 0 and cells is 0 → offline
            soc_data    = state.get("soc", {})
            status_data = state.get("status", {})

            self.bms_connected   = bool(status_data.get("cells", 0))
            self.battery_soc     = float(soc_data.get("soc_percent", 0.0))
            self.battery_voltage = float(soc_data.get("total_voltage", 0.0))
            self.battery_current = float(soc_data.get("current", 0.0))
            self.battery_errors  = state.get("errors", [])

            if not self.bms_connected:
                self.battery_level = "OFFLINE"
                problems.append("BMS OFFLINE")
                return

            # BMS fault codes
            if self.battery_errors and self.battery_errors != ["BMS communication offline"]:
                problems.append(f"BMS FAULTS: {', '.join(self.battery_errors[:2])}")

            # SOC-based thresholds
            prev_level = self.battery_level

            if self.battery_soc <= self.battery_critical_pct:
                self.battery_level = "CRITICAL"
                problems.append(
                    f"🔴 CRITICAL BATTERY {self.battery_soc:.0f}% "
                    f"({self.battery_voltage:.1f}V)"
                )
            elif self.battery_soc <= self.battery_warn_pct:
                self.battery_level = "WARN"
                problems.append(
                    f"🟡 LOW BATTERY {self.battery_soc:.0f}% "
                    f"({self.battery_voltage:.1f}V)"
                )
            # Voltage-based fallback (if SOC reporting is unreliable)
            elif self.battery_voltage > 0 and self.battery_voltage <= self.battery_critical_volt:
                self.battery_level = "CRITICAL"
                problems.append(
                    f"🔴 LOW PACK VOLTAGE {self.battery_voltage:.1f}V"
                )
            elif self.battery_voltage > 0 and self.battery_voltage <= self.battery_warn_volt:
                self.battery_level = "WARN"
                problems.append(
                    f"🟡 LOW PACK VOLTAGE {self.battery_voltage:.1f}V"
                )
            else:
                self.battery_level = "OK"

            # Log transitions
            if self.battery_level != prev_level:
                self._log(
                    f"BATTERY: {prev_level} → {self.battery_level} "
                    f"(SOC={self.battery_soc:.0f}%, V={self.battery_voltage:.1f}V)"
                )

        except Exception as e:
            self._log(f"BMS state read error: {e}")
            self.battery_level = "OFFLINE"

    # ─────────────────────────────────────────────────────────
    # 3. SITL failure injection (testing only)
    # ─────────────────────────────────────────────────────────

    async def enable_failure_injection(self):
        try:
            await self.drone.param.set_param_int("SYS_FAILURE_EN", 1)
            self._log("SYS_FAILURE_EN = 1 (failure injection enabled)")
            return True
        except Exception as e:
            self._log(f"Could not enable failure injection: {e}")
            return False

    async def inject_failure(self, unit_name, type_name, instance=0):
        try:
            unit  = self.UNIT_MAP[unit_name]
            ftype = self.TYPE_MAP[type_name]
            await self.drone.failure.inject(unit, ftype, instance)
            self._log(f"Injected: {unit_name} → {type_name} (instance {instance})")
            return True
        except Exception as e:
            self._log(f"Injection failed: {e}")
            return False

    async def reset_failure(self, unit_name, instance=0):
        return await self.inject_failure(unit_name, "OK", instance)

    # ─────────────────────────────────────────────────────────

    def _log(self, msg):
        print(msg)
        self.log_queue.append(msg)