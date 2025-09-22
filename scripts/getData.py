from serial import Serial

class BWT901(Serial):
    def __init__(self, Port):
        super().__init__(Port, baudrate=115200, timeout=1)

    def _s16(self, h, l):
        v = (h << 8) | l
        return v - 0x10000 if v >= 0x8000 else v

    def readData(self):
        while True:
            b = super().read(size=1)
            if not b:
                continue
            if b != b'\x55':          # header
                continue
            flag = super().read(size=1)
            if len(flag) != 1 or flag != b'\x61':   # 기본 프레임만 사용(Acc+Gyro+Angle)
                # 다른 플래그(0x71 등)는 건너뜁니다. 필요하면 분기 추가
                continue
            payload = super().read(size=18)
            if len(payload) != 18:
                continue

            axL, axH, ayL, ayH, azL, azH, wxL, wxH, wyL, wyH, wzL, wzH, \
            rL, rH, pL, pH, yL, yH = payload

            # signed 16-bit로 변환
            ax = self._s16(axH, axL) / 32768.0 * 16.0
            ay = self._s16(ayH, ayL) / 32768.0 * 16.0
            az = self._s16(azH, azL) / 32768.0 * 16.0
            wx = self._s16(wxH, wxL) / 32768.0 * 2000.0
            wy = self._s16(wyH, wyL) / 32768.0 * 2000.0
            wz = self._s16(wzH, wzL) / 32768.0 * 2000.0
            roll  = self._s16(rH, rL) / 32768.0 * 180.0
            pitch = self._s16(pH, pL) / 32768.0 * 180.0
            yaw   = self._s16(yH, yL) / 32768.0 * 180.0

            return {
                "ax": ax, "ay": ay, "az": az,
                "wx": wx, "wy": wy, "wz": wz,
                "Roll": roll, "Pitch": pitch, "Yaw": yaw
            }
