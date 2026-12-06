# Drone Final5: phân tích và lộ trình ghép lõi điều khiển ArduPilot

Ngày 06/12/2026. Phạm vi: phân tích, thiết kế các bước ghép; chưa sửa firmware.

## 1. Kết luận và nền đối chiếu

**Có thể ghép lõi điều khiển ArduPilot vào cấu trúc Final5. Nên giữ driver cảm biến, bộ ước lượng và quản lý chuyến bay làm nền, rồi thay từng vòng điều khiển qua giao diện dữ liệu xác định rõ.**

Công việc lớn nằm ở quy ước trục, thang đầu ra/mô hình motor, trạng thái nội bộ khi chuyển chế độ và các liên kết ngược từ controller về EKF. Chỉ thay PID mà bỏ các chỗ này sẽ không tái tạo cách làm việc của controller gốc.

| Mục | Nền đã kiểm tra |
|---|---|
| Firmware | `Drone final5.zip`, đúng tệp mày xác nhận đang bay |
| Kích thước | 142.718 byte |
| SHA-256 | `cbacd3ed90f70aff1b1056cf904da6f37309bc0ccd926ff0a4dc589795a0c56a` |
| Nội dung | 61 tệp: 25 `.cpp`, 36 `.h`; 10.743 dòng văn bản theo công cụ đếm dòng |
| ArduPilot đối chiếu | Tag `Copter-4.7.3` |
| Commit đã tải và xác nhận | `d9c5097c3d8333435712ffed86bca8ce00c4bb46` |
| Kiểu tích hợp | Tách lõi C++, tiếp tục dùng firmware Arduino/PlatformIO hiện tại |

Đã kiểm tra cấu trúc toàn bộ gói và đọc sâu luồng chạy, IMU, đầu ra EKF, controller, quản lý chuyến bay, mixer, DShot, tham số và các giao diện liên quan. Hai tệp cấu hình/radio đã được bổ sung và đọc; kết quả ở Mục 15. Chưa có phép đo thời gian trên F405 hay thử bay controller mới. Các vị trí `tệp:dòng` trỏ vào đúng ZIP này và tệp RadioLink bổ sung; không trỏ vào bản cũ.

**Đã nhận đủ hai tệp từng thiếu trong ZIP:** `platformio(2).ini` làm cấu hình `platformio.ini`, và `RadioLink(20261205-174555).cpp` làm `src/RadioLink.cpp`. Đã chuẩn bị bản sao dùng để thử build, giữ nguyên byte của 63 tệp đầu vào. Không sửa thuật toán hay lấy RadioLink từ Final4.

Cấu hình chưa khóa phiên bản platform/framework và một số thư viện. Vì vậy có đủ nguồn/cấu hình để kiểm tra tiếp, nhưng chưa thể khẳng định môi trường phân giải mới giống môi trường đã tạo firmware đang bay. Bước 0 vẫn cần ghi nhận phiên bản package và kết quả build thực tế.

## 2. Luồng chạy thực tế

### 2.1. Fast loop

`main.cpp:59–83` chạy chu kỳ danh định 2.000 µs, theo thứ tự:

1. Áp dụng offset lắp IMU được nhận khi chưa ARM.
2. `ImuICM20602::update`: đọc IMU, lọc, đóng dấu thời gian.
3. `NavigationEstimator::update`: dự đoán/fusion, publish trạng thái hiện tại.
4. `NavigationMeasurements::update`: bù flow, đưa mẫu hợp lệ vào hàng đợi EKF.
5. `FlightManager::update`: ARM, cất/hạ cánh, mất sóng, mất Z, gọi vòng Z.
6. `PositionController::update`: tính roll/pitch yêu cầu khi POS hoạt động.
7. `AttitudeController::update`: chọn mục tiêu, chạy vòng góc/rate, gọi mixer.
8. `EscDshot::updateOutput`: chuyển lệnh bốn motor sang DShot.
9. Ghi thời gian vòng nhanh.

Flow được xếp hàng sau lần chạy EKF cùng tick; EKF xử lý ở tick sau khi đến đúng epoch fusion. Cầu nối controller đọc output đã publish; giữ thứ tự này trong giai đoạn đầu.

```mermaid
flowchart TD
    S["Driver cảm biến"] --> E["EKF hiện tại"]
    E --> B["Cầu nối trạng thái"]
    R["RC và tham số"] --> F["FlightManager"]
    B --> F
    F --> T["Mục tiêu và chế độ"]
    B --> C["Lõi điều khiển"]
    T --> C
    C --> M["Mixer và mô hình motor"]
    M --> D["DShot hiện tại"]
    M --> L["Giới hạn thực tế"]
    L --> C
    F --> D
    C --> P["Trạng thái Pilot Brake Hold"]
    P --> E
```

Nhánh FlightManager→DShot thể hiện quyền ARM/STOP; không thêm một vòng xuất motor song song.

### 2.2. Vai trò các nhóm tệp

| Nhóm | Tệp chính | Hướng tích hợp |
|---|---|---|
| IMU | `ImuICM20602`, `CalibrationConfig` | Giữ nguồn gyro/force, timestamp và hiệu chuẩn |
| Baro | `BarometerBMP388` | Giữ lấy mẫu, áp suất và lấy mốc |
| Flow/range | `OpticalFlowMTF`, `NavigationMeasurements` | Giữ MSP V2, bù gyro, ghép thời gian |
| GPS/heading | `GpsReader`, `GpsParser`, `GpsAutoConfig`, `HomeReference`, `Magnetometer` | Giữ dữ liệu/mốc local |
| Ước lượng | `NavigationEstimator`, `NavigationEskf` | Cấp trạng thái, tuổi dữ liệu, session và validity |
| Chuyến bay | `FlightManager` | Giữ chủ sở hữu ARM, cất/hạ cánh, RC failsafe, điều kiện phục hồi |
| Điều khiển | `AttitudeController`, `AltitudeController`, `PositionController` | Giữ facade khi có thể; thay lõi từng giai đoạn |
| Chấp hành | `MotorMixer`, `EscDshot`, `Dshot4F405` | Ghép phân phối lực và phản hồi giới hạn; giữ driver phần cứng |
| RC/tune | `RadioProtocol`, `ParameterManager`, `RadioLink` | Giữ nghĩa gimbal; quản lý riêng tham số mới |
| Quan sát | `Telemetry`, `Debug`, `MotionMonitor` | Log đúng dữ liệu điều khiển, có ngân sách |
| Hạ tầng | `Pins`, `SensorI2c`, `PowerMonitor`, `AppConfig`, `main` | Giữ pin/bus/lịch; đo lại tài nguyên |

## 3. Controller hiện tại đang làm gì

### 3.1. Attitude và rate

`AttitudeController.cpp` đang gộp: điều kiện IMU/ARM; chặn gesture/idle; chọn mục tiêu ALT/POS; RC failsafe; slew chuyển ALT/POS; vòng góc; PID rate; gọi mixer.

Vòng góc dùng lỗi Euler roll/pitch nhân Kp để tạo rate mục tiêu. Rate roll/pitch có P/I/D trên gyro đo; yaw có P/I. Hiệu chỉnh xuất theo µs, cộng vào ga nền.

| Đại lượng | Giá trị nguồn | Vị trí |
|---|---:|---|
| Góc roll/pitch tối đa | ±40° mỗi trục | `AttitudeController.cpp:12` |
| Rate tối đa | ±250°/s | Dòng 13 |
| I roll/pitch và yaw | ±50 /±80 µs | Dòng 15–16 |
| Hiệu chỉnh tối đa | ±400 µs mỗi trục | Dòng 17 |
| Bắt đầu tích phân | Ga nền >1.150 µs | Dòng 21 |
| LPF D | 30 Hz | Dòng 25 |
| Slew chuyển ALT/POS | 120°/s theo vector góc | Dòng 35,318–329 |

Slew này chỉ chạy khi trạng thái POS đổi, không làm mượt mọi lệnh gimbal. ArduPilot có tạo mục tiêu góc/rate/gia tốc nội bộ; phải chọn một nơi sở hữu shaping, tránh chồng hai bộ cùng nhiệm vụ.

Khi IMU/attitude lỗi hoặc chưa ARM, hàm hiện reset và STOP. Vì vậy không gọi nguyên `AttitudeController::update` để đối chiếu mà tưởng nó chỉ tính toán: hàm có tác dụng phụ xuống ESC.

### 3.2. Z

Chuỗi hiện tại: P vị trí→Vz mục tiêu→slew Vz→PI vận tốc với D dùng gia tốc Z→bù nghiêng→ga nền. Có học ga treo. Khi thả cần, đặt Vz mục tiêu 0 để phanh; đợi |Vz| <5 cm/s và mục tiêu gần 0 liên tục 250 ms rồi chốt độ cao (`AltitudeController.cpp:122–203`).

ArduPilot có chuỗi vị trí→vận tốc→gia tốc→thrust, gồm **vòng gia tốc riêng**. Nhánh D gia tốc của Final5 không tương đương vòng đó. Thay Z phải có giai đoạn độc lập và log gia tốc mục tiêu/đo, hover, thrust.

### 3.3. XY

POS đang dùng cách lái vận tốc:

- Trường RC tên góc được chuẩn hóa theo ±15°, rồi nhân vận tốc tối đa.
- Khi lái: target vị trí theo vị trí đo; không kéo drone về một điểm ảo chạy trước.
- Thả cần: Brake, V mục tiêu ngược chiều V đo theo `K_BRAKE_XY`, rồi slew mục tiêu.
- Phanh xong: chốt vị trí tại điểm dừng, vào Hold.
- Vòng vận tốc xuất hiệu chỉnh góc; xoay từ local cố định về thân.

**Giữ cách lái vận tốc.** `AC_Loiter` có cách diễn giải cần theo gia tốc/góc và tích phân quỹ đạo riêng; chép cả lớp sẽ đổi cảm giác gimbal. Phù hợp hơn là lấy shaping vận tốc/gia tốc và vòng NE của `AC_PosControl`, nối với nghĩa RC hiện tại.

### 3.4. Các số phải lấy theo Final5

| Nội dung | Giá trị đọc trong mã | Ghi chú |
|---|---:|---|
| Giới hạn XY | 350 cm/s =3,5 m/s | `ControlConfig.h:4`; comment 50 cm/s đã cũ |
| Góc POS / I XY | 40° /10° | Cùng tệp; cuối vòng còn giới hạn vector góc |
| Gia tốc mục tiêu Pilot/Brake/Hold | 150 /200 /100 cm/s² | `PositionController.cpp:21–23` |
| Deadband vị trí/V đo XY | 1 cm /1 cm/s | Dòng 10,50 |
| Xác nhận phanh XY | ≥150 ms | Ngưỡng V đo còn xét sigma EKF; dòng 371–384 |
| Slew cất cánh tăng/giảm tối đa | 800 /600 µs/s | `AltitudeControlConfig.h:9–10`; tăng còn nhân độ lệch cần |
| Ngưỡng cất cánh→hold | 5 cm | Thêm điều kiện ga, estimator, laser |
| Vz có lệnh /gia tốc mục tiêu Z | ±200 cm/s /200 cm/s² | Chưa chứng minh TX gửi đủ dải |
| Hạ gần đất | ≤40 cm/s dưới 100 cm nếu laser xác nhận | Hằng thực dùng khác comment 50 cm/s |
| RC loss | Sau timeout hợp lệ >300 ms, reset lệnh và tắt yêu cầu POS; FlightManager yêu cầu hạ, attitude phẳng R/P và yaw rate 0 | Giới hạn hạ thấp vẫn áp dụng; chi tiết Mục 15 |
| Gain Z mặc định | 2 /1,9 /2,5 /0,4 | Kp vị trí /Kp,Ki,Kd vận tốc; có thể bị tune ghi đè |
| BMP388 | OSR ×8, ODR 25 Hz, IIR 0 | `BarometerBMP388.cpp:294–306`; output raw tại 459–465 |
| MTF | MSP V2 | Range `0x1F01`, flow `0x1F02` |
| Range→baro cho ALT /POS | 0,8–1,2 m /1,8–2,0 m | `NavigationEstimator.cpp:739–742`; còn xét terrain/quality |
| GPS Vz | Fusion đang bật | `NavigationEstimator.cpp:23,1257–1276` |
| GPS Z | Có event/log; nhánh GPS không cập nhật vị trí Z | `NavigationEstimator.cpp:1237–1286` |

Không tự đổi giới hạn về yêu cầu cũ trong khi chuyển controller. Gain defaults chưa phải bằng chứng gain thực TX đang áp dụng. Nếu muốn đổi cảm giác lái, làm có chủ đích ở bước tune sau.

## 4. Hợp đồng dữ liệu: đơn vị, hệ trục, thời điểm

### 4.1. Chọn output EKF hiện tại

- Covariance danh định 10 ms, fusion lag 140 ms: `NavigationEstimatorConfig.h:5,27`.
- `NavigationEstimator::filter().x` là lõi fusion tại `coreUs` trễ.
- `output().nominal` lấy từ predictor rồi publish về thời điểm mẫu IMU hiện tại: `NavigationEstimator.cpp:1861–1867`.
- Góc, gyro đã trừ bias, XY cấp controller publish ở `1380–1399`.

**Controller mới lấy đầu ra hiện tại đã publish.** Đọc `filter().x` sẽ ghép phản hồi khác thời điểm. Không kết luận feedback controller hiện tại trễ toàn bộ 140 ms chỉ vì fusion lag đặt 140 ms.

### 4.2. Bảng ánh xạ

| Dữ liệu | Final5 | Hợp đồng mới |
|---|---|---|
| Attitude | Độ; pitch dương chúi đầu, yaw dương CCW | Quaternion/radian cùng quy ước FRD và local Down-positive |
| Gyro | °/s, đã lọc/trừ bias | rad/s cùng hệ thân với quaternion, đổi một lần |
| XY public | cm, X local và Y đã đảo dấu từ lõi | m trong local cố định; không xoay lại theo yaw hiện tại |
| V XY | cm/s | m/s, cùng hệ với vị trí |
| Z,Vz | cm,cm/s; lên dương | m,m/s; xuống dương |
| Gia tốc thế giới | `out.acceleration`, đã bỏ g, m/s² | Đổi hệ trục, không bù g thêm lần nữa |
| Z cho D cũ | `imu.accZMps2`, LPF 5 Hz | Chọn tín hiệu/lọc theo vòng gia tốc mới, chưa mặc định giữ filter cũ |
| RC POS | Trường tên góc mang yêu cầu vận tốc | V mục tiêu thân rồi đổi về cùng local |
| Timestamp/dt | `lastUpdateUs`, hiệu hai mẫu IMU | Một snapshot; dấu µs, dt giây; mỗi mẫu tính một lần |
| Validity | Cờ attitude/Z/XY, raw health, age | Giữ riêng từng chức năng, không gộp mọi lỗi |
| Saturation | Chưa trả controller | Cờ R/P/Y, throttle lower/upper và vector giới hạn XY khi cần |

### 4.3. Phép đổi hệ trục ứng viên

`NavigationEskf.h` dùng sensor RH và world RH Z lên; public XY dùng X,-Y. Nguồn ArduPilot dùng thân FRD và NED. Nếu giữ cùng hướng X local và đã xác nhận trục sensor/thân, ứng viên đổi cơ sở là:

\[
S=\operatorname{diag}(1,-1,-1),\quad R_{mới}=S R_{gốc}S^T.
\]

Với quaternion scalar-first `(w,x,y,z)` chưa áp offset lắp, quan hệ trên tương ứng `(w,x,-y,-z)`; gyro đổi `(gx,-gy,-gz)`; nominal p/v đổi `(x,-y,-z)`. Đây là quan hệ toán của giả thiết cơ sở đã nêu, **chưa phải mapping xác minh trên mạch**.

Local không bắt buộc X là Bắc thật. Nếu giữ local, yaw và mọi mục tiêu phải cùng local. Không gọi nó là tọa độ Bắc/Đông địa lý khi chưa xoay theo `frameHeadingDeg`.

**Offset lắp cần xử lý riêng:** publish đang trừ offset theo Euler khi xuất `imu.rollDeg/pitchDeg`, nhưng quaternion nominal chưa có phép trừ này. Copy quaternion sau đổi dấu sẽ chưa cho controller mới cùng attitude đã hiệu chuẩn mà controller cũ dùng. Cầu nối phải thống nhất attitude, gyro, lực riêng và offset trong cùng hệ thân; không chữa bằng những lần đảo dấu rời rạc.

Thử nghiệm: nghiêng từng trục khi tháo cánh; gyro cùng chiều đạo hàm góc; yaw qua ±180°; quaternion khớp attitude đã hiệu chuẩn; tăng cao làm Z Down âm; phép đổi ngược khôi phục dữ liệu. Kiểm tra cả ma trận quay, không chỉ tư thế ngang.

### 4.4. Trọng lực

`Filter::acceleration()` của Final5 đã xoay lực riêng trừ bias rồi trừ g. Trong nguồn, `get_estimated_accel_D_mss()` lấy gia tốc EF của AHRS và cộng g theo quy ước AHRS gốc. Thay getter bằng gia tốc chuyển động Final5 mà giữ phép cộng đó sẽ sai trọng lực.

Hợp đồng tách rõ lực riêng và gia tốc chuyển động đã bù g. Khi đứng yên, gia tốc chuyển động gần 0, không gần ±9,81 m/s².

## 5. Các liên kết sâu phải xử lý

| Vấn đề xác nhận từ mã | Ảnh hưởng khi ghép | Giải pháp |
|---|---|---|
| FlightManager gọi Z và tự đặt `velocityIntegralUs`, target/ga (`132–155`, `499–507`) | Thay Z nhưng giữ cách chạm I cũ sẽ seed sai | Có API vào/ra Z nhận trạng thái đo và output đang dùng; core mới tự seed I đúng công thức |
| EKF đọc Hold/Brake, `altitudeHoldActive`, `altitudeBraking` để chỉnh gate (`NavigationEstimator.cpp:192–304,338–450`) | Bỏ cập nhật phase sẽ đổi ngầm hành vi EKF | Facade xuất phase tương thích đúng nghĩa; kiểm tra gate theo từng phase |
| Vòng tính toán và ARM/RC/mixer cùng file attitude | Chép đè sẽ mất logic quản lý | Thay lõi nội bộ, giữ quyền chọn mục tiêu/chấp hành |
| D rate cũ dùng âm đạo hàm gyro; AC_PID dùng đạo hàm error đã lọc | Gain cũ không tái tạo phản ứng với target thay đổi | Test target và measurement riêng; tune D/FF với shaping mới |
| D XY cũ cộng `Kd*a_xy`; AC_PID_2D dùng đạo hàm error | Khi target đứng yên, D theo error thường đối dấu a đo | Đối chiếu dấu/log; không copy dấu/gain mù. Chưa kết luận đây là nguyên nhân giật thực tế |
| XY cũ xuất góc, nguồn xuất gia tốc | Chỉ chia cm→m chưa đủ đổi gain | Ghi đơn vị gain và tune trong miền gia tốc |
| Z nguồn có vòng gia tốc | Không ánh xạ 1:1 bộ Kp/Ki/Kd Z cũ | Kiểm chứng riêng vòng gia tốc→thrust |
| Z cũ đã bù nghiêng/học hover | Ghép thêm nhánh nguồn có thể bù/học hai lần | Mỗi giai đoạn chỉ một chủ sở hữu angle boost, một chủ sở hữu hover |
| Target XY đã slew; attitude còn slew chuyển mode | Chồng shaper gây ì/phanh kéo dài | Chuyển quyền tạo quỹ đạo từng bước |
| POS vẫn có thể chạy khi Z degraded (`PositionController.cpp:614–615`) | Một cờ healthy chung sẽ đổi fallback | Giữ validity riêng attitude/Z/XY |
| POS mất hợp lệ clear target/I; vào lại chốt hiện tại (`625–634`) | Giữ target cũ có thể kéo về điểm không phù hợp | Có hợp đồng reentry, reset/session và chọn giữ/reset trim |
| Packet tune mang đơn vị cũ; chỉ được áp khi DISARM và cờ ARM nhận đang OFF | Có guard khi bay, nhưng vẫn có thể nạp sai nghĩa gain mới lúc cấu hình | Giữ guard hiện tại; config/schema riêng; ACK đúng giá trị; chỉ chuyển đổi khi đã chứng minh |
| Telemetry dùng phase và trường controller cũ | UI/log có thể đúng tên nhưng sai nghĩa | Giữ layout ban đầu; version khi đổi nghĩa hoặc thêm profile |

Đây là các khác biệt nguồn và yêu cầu tích hợp. Không dùng kiểm tra tĩnh để khẳng định nguyên nhân dao động/rơi của các chuyến bay trước.

## 6. Mixer, motor và đầu ra

### 6.1. Mixer hiện tại

| Motor | Vị trí/chiều quay theo comment nguồn | Pin | Công thức cũ |
|---|---|---|---|
| M1 | Sau phải, CW | PB9 | `T-R+P+Y` |
| M2 | Trước phải, CCW | PB7 | `T-R-P-Y` |
| M3 | Sau trái, CCW | PB8 | `T+R+P-Y` |
| M4 | Trước trái, CW | PB6 | `T+R-P+Y` |

`MotorMixer.cpp` kẹp riêng từng motor 1.000–2.000 µs rồi gọi EscDshot, chưa trả cờ saturation. Không lấy thứ tự Quad X mặc định của ArduPilot rồi gán motor cùng số: phải đối chiếu vị trí/chiều quay thật.

Nếu đã xác minh phép đổi trục ở trên và vẫn dùng mixer cũ làm cầu nối, hiệu chỉnh thân ArduPilot ứng viên cần đổi về quy ước cũ theo `(R,-P,-Y)` kèm thang đơn vị. Phải kiểm tra tổ hợp motor sửa nghiêng trước khi chấp nhận dấu.

### 6.2. Chuẩn hóa lệnh khác mô hình thrust

Có thể chuẩn hóa tương thích lệnh cũ:

\[
\mu=(u_{\mu s}-1000)/1000.
\]

Biến này chuẩn hóa **lệnh chấp hành**, chưa phải lực đẩy vật lý tuyến tính. Motor core nguồn tính trong miền thrust rồi áp thrust→actuator, spin min/max và bù điện áp nếu bật. Khi dùng lõi đó phải chuyển đúng cả chuỗi; không chỉ nhân output 0..1 với 1.000.

Lộ trình phân biệt:

1. Cầu nối chuẩn hóa tương thích để kiểm tra đơn vị, tái tạo lệnh cũ trong miền chưa bão hòa.
2. Phân phối lực/mô hình chấp hành mục tiêu lấy từ phần được chọn của AP_MotorsMatrix và thrust linearization; kiểm chứng ESC và tune lại ảnh hưởng lên rate trước khi thay Z.

Mô hình tuyến tính ban đầu chỉ là cấu hình kiểm chứng. Không áp mặc định thrust expo/bù điện áp của drone khác. Nếu chưa nhận dạng đường cong motor/cánh/pin, ghi rõ giới hạn đó và đo/tune từng bước.

### 6.3. DShot cần giữ đúng

- Driver dùng TIM1 + DMA2 Stream5 Channel6 ghi `GPIOB->BSRR`; PB6..PB9 là GPIO output, không dùng PWM TIM4 ở đây.
- DMA lặp frame 8 kHz; giá trị điều khiển mới từ fast loop danh định 500 Hz. Tần số frame không phải tần số feedback.
- `DSHOT_PERIOD_US=1000` là gate; main chỉ gọi output khoảng mỗi 2 ms, không có vòng điều khiển 1 kHz độc lập.
- Mỗi frame hoàn tất có ISR xây buffer; cần tính chi phí ISR trong tải CPU.
- EscDshot STOP khi <1.050 µs; vùng chạy kẹp tối thiểu 1.120 µs.
- Mapping thực ở `Dshot4F405.cpp:74–85`: `map(throttle,1000,2000,48,2047)` sau khi kẹp 1.120–2.000. Vì vậy 1.120 µs ra khoảng **287**, không phải 48 như comment đầu mút có thể khiến hiểu nhầm.

Giữ riêng STOP, idle và thrust điều khiển. Giới hạn phản hồi phải tính cả clamp ở wrapper ESC. Không đổi mapping/driver DMA cùng đợt ghép controller đầu tiên.

## 7. Nguồn ArduPilot sẽ trích

Mọi đường dẫn thuộc cùng commit chốt, không trộn `master`.

| Thành phần | Logic lấy | Giao tiếp cần thay |
|---|---|---|
| `AC_PID/AC_PID.cpp/.h` | P/I/D, lọc target/error/D, reset, anti-windup, FF và limiter được chọn | AP_Param, cấu hình notch, logging |
| `AC_PID_Basic`, `AC_PID_2D`, `AC_P_1D`, `AC_P_2D`, helper P | Vòng Z, PID vector XY, P vị trí | Tham số, toán/vector, giới hạn |
| `AC_AttitudeControl_Multi.cpp:441` | Rate và cờ motor | AHRS, scheduler clock, motor object, FF riêng |
| `AC_AttitudeControl.cpp:404` | Roll/pitch angle + yaw rate, shaping động học | Snapshot attitude, dt, config |
| `AC_AttitudeControl.cpp:989` và helper | Quaternion, phân tách thrust/heading, rate feedforward | Attitude/gyro đo, reset/state |
| `AC_PosControl.cpp:544,697` | Khởi tạo và vòng NE | Local state, validity/scale, giới hạn, reset EKF |
| `AC_PosControl.cpp:888,1072` | Khởi tạo và chuỗi Z | Gia tốc đúng nghĩa, hover, thrust limit, handover |
| `AP_Math/control.cpp:172,220,259,346` | Quỹ đạo giới hạn V/a/jerk | Kiểu toán tối thiểu, dt và xử lý lỗi |
| Vector/quaternion và Filter cần thiết | Toán/lọc được gọi trực tiếp | Bỏ phụ thuộc nền không dùng, bộ nhớ cố định |
| `AP_MotorsMatrix.cpp:213`, thrust linearization | Phân phối lực, saturation, actuator | Motor thực, ESC, nguồn pin nếu dùng bù điện áp |
| `AC_Loiter` | Tham khảo braking/jerk và entry | Không bê nguyên cách diễn giải gimbal/avoidance |

**FF cần đọc đúng API:** `AC_PID::update_all()` trả P+I+D, FF lấy riêng và rate core đưa riêng xuống mixer. `AC_PID_2D::update_all()` đã cộng FF trong kết quả. Chuẩn hóa API mà bỏ khác biệt này có thể bỏ sót hoặc cộng hai lần FF.

Thay các kết nối nền `AP_AHRS/AP::ahrs`, `AP_HAL`, `AP_Scheduler`, `AP_Param`, logging và reset notification bằng giao diện nhỏ. Không kéo cả cây AHRS/HAL chỉ để vài getter biên dịch. Avoidance, scripting, mission, SITL không nằm trong bộ lõi dự kiến.

Giữ thông tin bản quyền, giấy phép GPL và nguồn commit khi trích. Mỗi hàm chuyển có đối chiếu hàm nguồn, thay đổi và ca kiểm chứng.

## 8. Kiến trúc module mục tiêu

Tên dưới đây là đề xuất, chưa tạo trong firmware:

| Module | Trách nhiệm |
|---|---|
| `ControllerTypes` | Trạng thái, target, kết quả, saturation, validity, timestamp, reset/session |
| `ControllerBridge` | Snapshot Final5, đổi đơn vị/trục, kết quả/phase về facade hiện tại |
| `ControllerConfig` | Tham số có đơn vị/version, chọn backend theo build hoặc khi DISARM |
| `ArduControlMath` / `ArduPid` | Toán, lọc, PID đã tách |
| `ArduAttitudeCore` | Shaping attitude/rate và tính yêu cầu R/P/Y |
| `ArduPositionCore` | Quỹ đạo, XY/Z và khởi tạo khi kích hoạt |
| Mixer/actuator facade | Bố trí motor, giới hạn thực, actuator, nối driver DShot hiện tại |

Snapshot tối thiểu: quaternion/gyro cùng thân; p/v/a local; lực riêng khi cần; timestamp và dt; validity riêng; session/reset; thrust đang thực dùng; saturation từ lần phân phối trước; ARM/idle/control permission.

Một nhánh có quyền xuất motor. Core không tự đọc bus, không chạy lại EKF, không tự đổi ARM. Core đối chiếu chỉ tính/ghi kết quả, không STOP hoặc sửa target/gain của controller đang bay.

## 9. Lộ trình từng bước và điều kiện chuyển bước

Mỗi bước giữ được bản nền quay lại. Chọn backend khi DISARM/khởi động; không tự đổi controller giữa chuyến bay trong đợt đầu. So sánh hai controller trên cùng dữ liệu kiểm tra được số học/độ liên tục, chưa chứng minh ổn định vòng kín.

### Bước 0 — Hoàn chỉnh, đóng băng bản đang bay

**Đầu vào:** Final5 cùng `.ini` và `src/RadioLink.cpp` đã được bổ sung. Cấu hình lib_deps đã đọc; chưa thấy khai báo thư viện tự viết ngoài gói.

**Làm:** chốt compiler/core/lib/flags; build nguyên bản; ghi Flash/RAM, version/hash; xác nhận gain thực được TX áp dụng. Giữ binary đang bay nếu còn.

**Đạt khi:** tái tạo được build nguyên bản có cấu hình xác định, không đoán bằng tệp bản cũ. Hiện đã đủ tệp đầu vào và kiểm tra đường RC/tune/telemetry. Kết quả thử môi trường build và phần còn cần khóa phiên bản được ghi tại Mục 15.

### Bước 1 — Đo nền, chốt bài so sánh

**Tệp:** main, Telemetry/Debug, dữ liệu diagnostics. Đã xác định Telemetry::update được gọi theo gói hợp lệ trong RadioLink, không phải một task log độc lập.

**Làm:** log thời gian fast loop/controller, sensor ages, phase/validity, góc/rate mục tiêu/đo, ga nền và bốn motor trước/sau giới hạn, gain áp dụng. Giữ nguyên đường output và cấu hình cảm biến.

**Đạt khi:** timestamp thống nhất, log không tăng lỗi vòng nhanh hoặc mất RC/sensor; có số liệu nền về bám góc, dao động Z/XY và phanh từ cùng bài đo. Chưa có dữ liệu này thì chưa đưa ra gain tối ưu.

### Bước 2 — Cầu nối chỉ đọc, chứng minh hợp đồng

**Tệp dự kiến:** ControllerTypes, ControllerBridge, ControllerConfig; nối main khi triển khai.

**Làm:** tập trung quy đổi Mục 4 vào một chỗ; đọc predictor hiện tại; ghép timestamp/validity; kiểm tra offset/trục, motor, nghĩa RC. Chưa để output cầu nối điều khiển motor.

**Đạt khi:** chuyển động thử đúng dấu; round-trip khôi phục dữ liệu; quaternion chuẩn hóa và khớp attitude hiệu chuẩn; Z/V/a đúng đơn vị; không dùng nhầm lõi fusion trễ. Kiểm tra session/reset và micros wrap.

### Bước 3 — Tách toán/PID, kiểm chứng với nguồn

**Nguồn:** PID/P cần thiết, math/vector/quaternion/filter được chọn.

**Làm:** thay phụ thuộc nền bằng config/state nhỏ; giữ thứ tự tính/reset/limit/FF. Dùng harness đối chiếu với nguồn ở target/measurement step, ramp, dt biến thiên, bão hòa kéo dài, reset và dữ liệu không hữu hạn.

**Đạt khi:** sai khác số học trong dung sai được định nghĩa; có bảng giữ/thay/vô hiệu nhánh nguồn. Facade có policy dữ liệu lỗi; không coi trả 0 của PID là đủ để quyết định STOP.

### Bước 4 — Chuẩn bị mixer và miền chấp hành

**Tệp:** MotorMixer, facade EscDshot, diagnostics; giữ driver DMA.

**Làm theo hai lượt:** (a) xác nhận chuẩn hóa tương thích và tái tạo lệnh cũ, motor order, STOP/idle; (b) tách logic phân phối nguồn, cờ saturation, mô hình thrust→actuator và đầu mút ESC. Ghi rõ cấu hình tuyến tính kiểm chứng và cấu hình đã nhận dạng/tune.

**Đạt khi:** yêu cầu từng trục tạo đúng tổ hợp motor; mọi output hữu hạn và có giới hạn; saturation phản ánh thực tế và nối anti-windup. Không âm thầm đổi 1.120 µs→DShot khoảng 287. Thay mô hình chấp hành cần đo riêng trước khi chốt tune rate cuối cùng.

### Bước 5 — Ghép vòng rate

**Tệp:** core rate/PID mới, AttitudeController, mixer facade, config/diagnostics.

**Làm:** giữ vòng góc/chọn target cũ, rate mới nhận gyro/target đã quy đổi và giới hạn thực từ mixer. Đối chiếu offline trước; chạy song song trên F405 chỉ khi đo đủ CPU, không gọi nguyên hàm cũ có tác dụng phụ.

**Đạt khi:** sửa roll/pitch/yaw đúng chiều; I không tăng thêm về phía không đáp ứng được; reset không tạo xung D; log tách P/I/D/FF. Sau bench mới chọn backend mới cho một build thử và tune rate. Không trộn hai output hoặc tự chuyển lại controller giữa chuyến bay.

### Bước 6 — Ghép quaternion attitude và shaping góc/rate

**Nguồn:** input roll/pitch angle + yaw rate, quaternion controller và helper cần thiết.

**Làm:** quaternion/gyro cùng thân đã thống nhất offset; giữ yaw theo RC; quản lý yaw target nội bộ khi vào/ra mode; đặt gia tốc góc/time constant. Thay đúng phần tạo target, xét slew ALT/POS cũ để không làm mượt hai lần.

**Đạt khi:** target góc tạo rate đúng chiều/hữu hạn; qua ±180° không nhảy; ALT/POS/RC loss đúng quyền lệnh; bám attitude/rate được so sánh với nền sau tune.

### Bước 7 — Ghép Z với vòng gia tốc riêng

**Tệp:** AltitudeController/core mới, FlightManager, config Z và telemetry.

**Làm:** nối position→velocity→acceleration→thrust; cấp gia tốc đúng nghĩa; một chủ sở hữu hover/angle boost. Thay điểm FlightManager chạm I cũ bằng API entry/handover. Output đầu tick chuyển bắt đầu từ thrust đang dùng.

**Đạt khi:** cất cánh→hold, thả cần→phanh→chốt cao, mất Z→degraded và phục hồi có chuyển tiếp đo được. I gia tốc seed theo output/hover/P/FF của chính core mới, không gán số µs của I cũ. Tune vòng gia tốc trước, tiếp đến vận tốc/vị trí.

### Bước 8 — Ghép XY, giữ cách lái vận tốc

**Tệp:** PositionController/core mới, math/shaper, diagnostics.

**Làm:** giữ pilot velocity hệ thân rồi đổi về local estimator; dùng vòng NE/shaping nguồn. Chốt người sở hữu target vị trí, phase Brake/Hold và trim. Cấp saturation/control coast; giữ yaw RC, không vô tình dùng yaw tự động theo hướng bay của helper nguồn.

**Đạt khi:** đứng yên, lái từng hướng/chéo, đổi yaw rồi lái, phanh và giữ điểm dừng đúng kỳ vọng; giới hạn theo vector; gia tốc/jerk target đo được. Không chồng slew cũ và shaper mới cùng nhiệm vụ.

### Bước 9 — Kiểm tra toàn bộ chuyển tiếp và liên kết EKF

**Tệp:** facade controller, FlightManager, trạng thái feedback EKF và telemetry.

**Làm:** chạy ma trận Mục 10; kiểm tra phase phản chiếu về cấu trúc cũ và gate không đổi do cờ bỏ sót. Log target/I/hover/output trước và sau sự kiện.

**Đạt khi:** quyền điều khiển đúng policy; không STOP một tick ngoài chủ đích; không lôi target cũ không hợp lệ; chỉ một nhánh xuất ESC. Thay đổi có chủ đích được ghi riêng cùng bằng chứng.

### Bước 10 — Chốt tham số và đo lợi ích

**Làm:** schema config riêng; ACK đúng config áp dụng; cùng điều kiện bài đo/nguồn sensor khi so sánh. Xem lại Flash/RAM/stack và thời gian khi RC, telemetry, GPS, sensor cùng hoạt động.

**Đạt khi:** log cho thấy bám rate/góc, Z/XY, thời gian/quãng đường phanh, mức thay đổi gia tốc và saturation tốt/xấu ra sao; có build/config quay lại. Tối ưu outer-loop frequency, thêm notch/bù điện áp hoặc đổi EKF là các đợt riêng khi có dữ liệu cần thiết.

## 10. Ma trận chuyển tiếp

| Sự kiện | Điều kiện phải giữ hoặc xác định rõ |
|---|---|
| Boot/DISARM | Target/I/filter khởi tạo xác định; không phát thrust tự động |
| Gesture ARM | Giữ điều kiện sensor/estimator, thời gian gesture và giới hạn motor hiện tại |
| ARM, baro đang lấy mốc | Giữ idle và quyền pilot; đổi datum baro không reset sai mốc Z |
| Cất cánh→hold | Khởi tạo từ Z/Vz/output hiện tại, thrust liên tục |
| Thả cần Z | Phanh rồi chốt cao; không kéo về target lỗi thời |
| ALT→POS khi trôi | Seed từ trạng thái thực, không giả V đo=0 |
| POS→ALT | Góc theo RC, target attitude liên tục, Z vẫn có quyền |
| RC loss | Radio reset lệnh và tắt yêu cầu POS; giữ phẳng R/P, yaw rate 0, yêu cầu hạ. Kiểm tra bàn giao POS→fallback |
| RC quay lại | Radio nhận lệnh/cờ mới ngay, có thể yêu cầu lại POS; lớp controller phải xử lý reentry và output liên tục |
| Mất range/flow còn aid khác | Theo validity thực EKF, không tạo vị trí bằng tích phân RC |
| Z degraded | Giữ fallback ga quanh hover và slew hiện tại; POS còn chạy nếu đủ điều kiện riêng |
| Z phục hồi | Xác nhận phục hồi rồi seed core mới, không dùng target trước sự cố |
| XY mất/có lại | Chốt clear/retain trim và target; xét fusionSession |
| Reset/session/datum | Phân biệt đổi bias baro, dịch gốc local, đổi attitude; có thông báo hoặc reinitialize đúng |
| Motor saturation | Rate/Z/XY nhận limit đúng nghĩa, I có thể giảm thoát saturation |
| Gần đất/touchdown | Giữ laser và thời gian xác nhận; không tự thêm lại tự hạ, hiện autoLandingActive bị ép false |
| Mất attitude/core numeric | Hiện force disarm/reset; không tự đổi policy trong đợt thay core |
| Mẫu lặp/dt lớn/micros wrap | Một mẫu tính một lần, policy dt lỗi thống nhất và quan sát được |

Mượt cần kiểm tra target, trạng thái nội bộ và output. Thêm LPF cuối output có thể che bước nhảy nhưng tạo trễ, không thay thế seed trạng thái đúng.

## 11. Timing, bộ nhớ và dữ liệu kiểm chứng

### 11.1. Ngân sách thời gian

Fast loop danh định 2 ms, thời gian còn lại dành RC/GPS/sensor. Guard radio 500 µs, GPS 350 µs, tác vụ nền 500–1.200 µs. Radio được xét mỗi 4 ms, GPS có service gap mục tiêu 4 ms. Đây là lịch nguồn đặt ra, chưa phải phép đo trên mạch.

Chỉ chứng minh controller <2 ms chưa đủ: phải có slot đủ dài phục vụ nền. EKF `WORK_BUDGET_US=650` giới hạn lúc bắt đầu thêm việc, không chứng minh WCET toàn hàm. `fastLateCount` hiện chỉ tăng nếu interval >2.500 µs (`NavigationEstimator.cpp:1488–1491`), chưa bắt mọi trễ so với 2.000 µs.

Đo baseline rồi thời gian từng module, phân vị/cực đại, sensor/RC service gaps, ISR DShot, tuổi mẫu/độ đầy queue. Chỉ chạy core đối chiếu trên F405 sau khi đo còn tài nguyên; ưu tiên offline.

Ban đầu giữ tần số hiện tại. Nếu hạ tần số controller vị trí, làm riêng: dt, shaper state, timeout, giữ output giữa lần tính và filter/gain phải xét cùng nhau. Không giả tick scheduler ArduPilot có cùng nghĩa vòng loop hiện tại.

### 11.2. Bộ nhớ

Đã có `.ini`, nhưng chưa có kết quả build/link map đủ để kết luận Flash/RAM còn bao nhiêu. Dùng cấp phát cố định, kiểu float rõ; không cấp phát động trong vòng nhanh. Giữ DMA buffer trong SRAM truy cập được bởi DMA, không tự chuyển vào CCM. Đo lại RAM/Flash/stack khi có build đầy đủ.

### 11.3. Log tối thiểu

| Nhóm | Trường cần ghi |
|---|---|
| Bản chạy | Firmware hash/version, backend, schema/config revision, gain áp dụng |
| Timing | Sample timestamp, dt, thời gian controller/fast loop, late count, service gaps |
| State | ARM/phase, Pilot/Brake/Hold, fallback reason, session/reset |
| Attitude/rate | Quaternion/góc thống nhất, rate target/đo, P/I/D/FF, giới hạn |
| Z | Z/Vz/az đo, target p/v/a, hover, thrust trước/sau limit |
| XY | p/v đo, p/v/a mục tiêu, góc yêu cầu, trim/I, giới hạn vector |
| Motor | R/P/Y/T yêu cầu, từng motor trước/sau limit, giá trị thực gửi, saturation |
| Estimator | Validity riêng, ages, accepted/rejected aid, gate/sigma, correction tracking |

Không cố đẩy toàn bộ ở 500 Hz qua NRF. Tách snapshot rate nhanh và log Z/XY chậm; giữ packet hiện tại trước, thêm profile có ngân sách sau. ZIP chưa có module logger SD để mặc định coi có đường log SD sẵn.

### 11.4. Thước đo chất lượng

Đặt trước bài đo và thước đo: RMS/đỉnh sai lệch rate/góc, overshoot, xác lập; thời gian/quãng đường phanh; tụt Z khi nghiêng; dao động XY/Z; gia tốc/jerk target; saturation; validity/age; timing.

Đây là tiêu chí sẽ đo, chưa phải kết quả đã đạt. Giữ vị trí/cao thật cần đối chiếu quan sát hoặc đo độc lập phù hợp: EKF tự báo đứng yên chưa chứng minh drone thật đứng yên. Thay controller không tự khắc phục sai trạng thái do sensor, luồng khí, offset hoặc thời gian đo.

## 12. Gain: đổi đơn vị và tune là hai việc

Ví dụ kiểm tra đơn vị: rate cũ dùng sai lệch °/s, output µs; cầu nối mới dùng rad/s và output chuẩn hóa theo 1.000 µs. Nếu cùng một thành phần P/I/D tuyến tính, hệ số đổi là:

\[
K_{mới}=K_{cũ}\frac{180}{\pi\,1000}.
\]

| Thành phần | Default cũ | Thuần đổi đơn vị |
|---|---:|---:|
| Roll P /I /D | 1,6 /20 /0,025 | 0,091673 /1,145916 /0,001432 |
| Pitch P /I /D | 1,7 /20 /0,023 | 0,097403 /1,145916 /0,001318 |
| Yaw P /I | 5,5 /10 | 0,315127 /0,572958 |

**Đây không phải bộ gain để nạp.** Bảng chỉ đúng dưới giả thiết thang output và cùng dạng thành phần tuyến tính. Nguồn khác lọc, D, shaping, FF, saturation và mô hình thrust; defaults có thể khác gain TX áp dụng. Z/XY còn khác cấu trúc, không chuyển cả bộ chỉ bằng phép tính trên.

Bước đầu dùng config mới độc lập, đơn vị rõ. Gói điều khiển RC 24 byte có thể giữ. Packet tune cũ không đủ FF/time constant/jerk/gain vòng gia tốc mới; phải chốt config/ACK trước khi cho TX tune core mới. Không đổi nghĩa trường cũ mà thiếu schema hoặc lớp chuyển đổi được kiểm chứng.

## 13. Phạm vi sửa theo tệp

| Tệp/nhóm | Giai đoạn | Nội dung |
|---|---|---|
| Types/bridge/config mới | 2 | Hợp đồng, quy đổi, chọn backend |
| Math/PID/core mới | 3,5,6,7,8 | Tính toán từ nguồn đã chốt |
| `main.cpp` | 1–2, các bước nối core | Snapshot đúng thời điểm, đo timing, một nhánh actuator |
| `AttitudeController.cpp/.h` | 5–6 | Giữ facade; thay rate rồi attitude |
| `MotorMixer.cpp/.h` | 4–5 | Thang output, bố trí motor, saturation feedback |
| `EscDshot.cpp/.h` | Nếu cần facade motor mới | Giữ mapping, phản chiếu limit thực, STOP/idle |
| `AltitudeController.cpp/.h` | 7 | Z, init và phase tương thích |
| `FlightManager.cpp` | 7,9 | Thay điểm chạm I cũ bằng API handover/reset |
| `PositionController.cpp/.h` | 8 | XY/shaper, giữ pilot velocity và phase |
| `DroneState.h` | Khi thêm diagnostics | Không chứa hai đơn vị khác nhau trong cùng trường |
| `ParameterManager`, cấu hình control | Khi bật tham số mới | Routing/schema/đơn vị |
| `Telemetry`, `RadioProtocol`, `RadioLink` | Khi cần tune/log mới | Giữ wire layout ban đầu; version khi đổi nghĩa |
| `NavigationEstimator` | Trước hết giữ thuật toán | Kiểm tra feedback phase/reset; chỉ sửa giao diện nếu facade chưa đủ |
| `Dshot4F405`, parser sensor, pinout | Giữ làm nền | Đổi ở đợt riêng nếu có vấn đề được chứng minh |

Số tệp từng đợt sẽ chốt sau Bước 0/API; không đụng toàn bộ ngay từ đầu.

## 14. Việc tiếp theo

**Đã nhận đủ tệp để tiếp tục Bước 0; việc kế tiếp là chốt môi trường build/tham số áp dụng, rồi Bước 1–2.** Lần sửa đầu chỉ thêm cầu nối/chẩn đoán có giới hạn tải, controller Final5 vẫn xuất motor. Khi bridge đúng trục, đơn vị, epoch và phase mới bắt đầu trích PID/rate.

Chưa cần thay EKF, cấu hình BMP388, parser MTF/GPS, driver DShot hoặc tay điều khiển để làm cầu nối. Nếu sau đó đổi giao thức tune, tách thành đợt riêng có schema rõ.

Sau mỗi bước ghi: tệp đã sửa, build/config, log, kết quả và quyết định chuyển bước. Mục tiêu mượt đánh giá bằng dữ liệu và chuyển tiếp, không dựa vào tên thuật toán.

## 15. Bổ sung từ platformio.ini và RadioLink hiện tại

### 15.1. Nhận dạng hai tệp mới

| Tệp nhận được | Dùng tại vị trí | SHA-256 |
|---|---|---|
| `platformio(2).ini` | `platformio.ini` | `b6031c9ca3bd64f726bc2cba39b2398ab6cd8c74ef4280edef5743e329fcc704` |
| `RadioLink(20261205-174555).cpp` | `src/RadioLink.cpp` | `b75cb804ee452c9f3c3565c3c61c5257bcd4f7c99ccbf61e89c497837ca72b3b` |

Đã chuẩn bị cây kiểm tra gồm 63 tệp đầu vào: 61 tệp từ ZIP và hai tệp bổ sung. Không thay đổi nội dung nguồn/config khi chuẩn bị.

### 15.2. Cấu hình build đã xác nhận

| Mục | Giá trị |
|---|---|
| Environment / board | `genericSTM32F405RG` |
| Platform / framework | `ststm32` / `arduino` |
| Nạp | ST-Link |
| Monitor | 115200 baud, DTR=1 |
| Build flags | `PIO_FRAMEWORK_ARDUINO_ENABLE_CDC`, `USBCON`, `SD_BUS_WIDE=SD_BUS_WIDE_1B` |
| RF24 | `nrf24/RF24@^1.6.1` |
| Các dependency khác khai báo | Adafruit BMP3XX, BusIO, Unified Sensor, DshotSTM32 từ GitHub, STM32duino STM32SD |

Platform không có số phiên bản; RF24 dùng khoảng caret, DshotSTM32 là URL Git không có commit và các thư viện còn lại cũng chưa khóa version. Do đó build mới có thể phân giải package khác máy đang dùng. Cần ghi lại danh sách platform/framework/toolchain/library thực tế từ máy đã build firmware đang bay hoặc từ lần build đối chiếu có kết quả rõ. Không sửa `.ini` để ép phiên bản trong lượt phân tích này.

Trong mã đang có, parser BMP388 và driver DShot đều tự viết; không thấy include trực tiếp Adafruit, DshotSTM32 hay STM32SD. Tuy vậy lần thử cho thấy PlatformIO vẫn biên dịch các thư viện được khai báo, gồm STM32SD/FatFs, và build dừng tại đó. Không tự xóa dependency vì tinh gọn cấu hình là thay đổi riêng. Có cờ SD 1-bit không đồng nghĩa ZIP đã có logger SD.

### 15.3. RC, radio và telemetry

| Nội dung | Kết quả đọc mã | Vị trí RadioLink.cpp |
|---|---|---|
| Tốc độ sóng | **RF24_1MBPS**, không phải 250 kbps | 316 |
| Kênh / địa chỉ | Dùng `AppConfig`: 76 / DRN01 | 315,323 |
| CRC / ACK | CRC 16-bit, Auto ACK, dynamic payload, ACK payload | 318–321 |
| Công suất ban đầu | PA_MIN; có logic tăng mức theo chất lượng/im lặng và reset có điều kiện | 20–129,317,333–339 |
| Retry cấu hình | `setRetries(5,5)` | 322 |
| Profile telemetry đang chọn | **Altitude** | 326–328 |
| Ngân sách đọc mỗi lượt | Tối đa 6 payload | 191–192 |
| Cách tạo telemetry | Một cơ hội gọi `Telemetry::update` cho mỗi gói hợp lệ được xử lý | 272–279 |

Comment nhắc 250 kbps ở phần guard công suất không đổi dòng lệnh `RF24_1MBPS`. Mọi đánh giá latency/tải của bản hiện tại phải dựa vào cấu hình thực này. Chưa có mã TX trong lượt này để kiểm chứng cấu hình ở đầu bên kia; không tự đổi radio trong quá trình ghép controller.

Telemetry đi theo luồng nhận gói, không chạy như logger nhanh độc lập. Thêm nhiều dữ liệu đối chiếu vào đường ACK có thể cạnh tranh với UI/IMU/MOT1 và ALT debug hiện tại. Bước log nền phải đo lượng nhận thực và service gap, rồi chọn profile/decimation phù hợp.

### 15.4. Đơn vị RC đã xác nhận

| Trường packet | Chuyển thành mục tiêu | Ý nghĩa cho cầu nối |
|---|---|---|
| `throttleCommand` | Float, kẹp -200..200 | cm/s, không phải throttle 0..1000 |
| `yawRateDps10` | Chia 10 | °/s; đổi rad/s và dấu đúng một lần |
| `pitchAngleCd` / `rollAngleCd` | Chia 100 | Độ trong ControlState; ALT dùng góc, POS chuẩn hóa để tạo vận tốc |
| `controlFlags` | ARM-enable và POS-enable | Là yêu cầu chế độ/quyền ARM, chưa phải trạng thái đã ARM |
| Mount offsets | Kẹp ±1500 centidegree, chia 100 | Nhận theo packet; main chỉ áp offset lúc chưa ARM |

Nguồn: `RadioLink.cpp:147–154,197–223`. Đã xác nhận cách phía drone giải mã, chưa xác nhận dải đầu vào thực tế TX đang phát. Không tự sửa comment cũ thành bằng chứng TX luôn phát đủ ±200 cm/s.

### 15.5. Tham số chỉ được áp khi DISARM và cờ ARM nhận OFF

Ba nhóm PID, POS và ALT đều có guard `!altitude.armed && !control.armSwitchEnabled` (`236–258`). Tham số được đi qua ParameterManager rồi yêu cầu ACK. POS/ALT có bước kiểm tra packet tương ứng; PID được giải mã/kẹp vào PidTuningState.

Điều này đính chính mức độ rủi ro đã nêu trước khi có file: **mã hiện tại không cho packet tune thay gain trong lúc đang ARM**. Tuy nhiên khi cấu hình trước chuyến bay, packet vẫn mang đơn vị/ngữ nghĩa controller cũ. Backend mới cần config/schema riêng hoặc phép chuyển đổi được kiểm chứng, đồng thời giữ guard hiện tại. Việc đã nhận đủ nguồn cũng chưa cung cấp giá trị gain TX thực sự đã gửi; vẫn cần ACK/log áp dụng để chốt bộ nền.

### 15.6. RC loss và RC recovery

`updateLinkStatus` dùng tuổi `lastPacketTimeMs` >300 ms. Khi timeout, radio đặt `linkActive=false` và gọi `resetCommands`: các mục tiêu về 0, cờ ARM-enable và POS-enable về false (`134–145,282–289`).

Kết hợp các module:

1. POS request về false nên PositionController thoát POS và clear đầu ra/trạng thái điều khiển theo nhánh hiện tại.
2. FlightManager thấy mất sóng; không coi cờ ARM vừa bị reset là lệnh tắt tay khi còn sóng; đi theo policy hạ của nó.
3. AttitudeController nhận link inactive, ép roll/pitch mục tiêu phẳng và yaw rate 0.
4. Khi packet RC mới hợp lệ trở lại, radio cập nhật lệnh/cờ và linkActive ngay. Nếu POS-enable trở lại true, controller cần xử lý reentry từ trạng thái hiện tại, không phục hồi target stale.

`lastPacketTimeMs` được cập nhật từ gói hợp lệ, gồm cả packet tune được chấp nhận khi DISARM. Trong khi ARM, tune không được chấp nhận nên không làm mới link qua nhánh đó. Đây là watchdog gói hợp lệ của implementation hiện tại, không có một watchdog RC riêng độc lập ở file này.

### 15.7. Trạng thái kiểm tra build

**Kết quả: build chưa thành công; đã dừng trước bước link do dependency SD.** Thử trên cây sao chép nguyên byte, không sửa firmware/config và không nạp phần cứng.

Môi trường thực tế được công cụ phân giải cho lần thử:

| Thành phần | Phiên bản |
|---|---|
| PlatformIO Core | 6.2.0 |
| ST STM32 platform | 20.1.0 |
| Arduino STM32 | 3.1.0; package `framework-arduinoststm32 4.30100.0` |
| GCC ARM | 12.3.1; package `1.120301.0` |
| CMSIS /CMSIS DSP | 6.3.0 /1.16.2 |
| RF24 | 1.6.2, phù hợp khoảng `^1.6.1` nhưng chưa biết giống máy đang bay không |
| DshotSTM32 | 0.1.0, Git commit prefix `1870674` |
| Adafruit BMP3XX /BusIO /Unified Sensor | 2.1.6 /1.17.4 /1.1.15 |
| STM32duino STM32SD /FatFs | 1.5.0 /2.0.3 |

Manifest board dùng cho lần thử: STM32F405RGT6 168 MHz, giới hạn khai báo 128 KB RAM và 1 MB Flash. Chưa có kết quả link để đo phần RAM/Flash đã dùng.

Lỗi compiler thực tế:

```text
STM32duino STM32SD/src/SdFatFs.cpp:58:7:
error: 'f_unmount' was not declared in this scope; did you mean 'f_mount'?
```

Kiểm tra source package vừa tải: STM32SD 1.5.0 khai báo dependency `FatFs` không khóa version, gọi `f_unmount` trong `SdFatFs::deinit()`. Header FatFs 2.0.3 có `f_mount`, không tìm thấy định nghĩa `f_unmount`. Đây là chỗ không khớp của bộ dependency vừa được phân giải trong phép thử; chưa xác nhận phiên bản máy đang dùng có cùng bộ này.

Đã tạo object cho đủ **26 tệp `.cpp` của dự án**, gồm RadioLink bổ sung; không thấy compiler error ở source dự án trong log lần thử. Điều này chỉ xác nhận qua bước biên dịch từng tệp, **không xác nhận đã link, có firmware dùng được hoặc chạy đúng trên phần cứng**.

Hướng xử lý cho đợt cấu hình sau: ghi lại bộ package của máy đang build thành công, khóa platform/framework và cặp SD/FatFs tương thích. Nếu xác nhận bản bay này không dùng SD, có thể xem xét loại dependency không dùng ở một đợt riêng. Chưa áp dụng hai hướng này trong lượt phân tích, chưa sửa hàm thư viện hoặc controller để né lỗi.

### 15.8. Thứ tự làm tiếp sau bổ sung

1. Chốt kết quả build và phiên bản package; giữ riêng phần chưa tái tạo đúng môi trường máy đang dùng.
2. Ghi bộ gain áp dụng qua ACK/log và số liệu timing nền.
3. Lần sửa đầu chỉ thêm bridge/types/config và chẩn đoán có ngân sách, không đổi đường xuất motor.
4. Giữ toàn bộ RC/ARM/tune guard, công suất radio và profile telemetry đang có trong đợt bridge.
5. Sau kiểm chứng trục, đơn vị và timestamp mới sang trích PID/rate.

## Nguồn đối chiếu

- [ZIP Final5 mày cung cấp](https://chatgpt.com/library?file_id=libfile_904d65c1796c81918970847942fe6587&account_id=personal). Số dòng nội bộ trỏ vào tệp sau khi giải nén ZIP này.
- [Cấu hình PlatformIO bổ sung](https://chatgpt.com/library?file_id=libfile_6039dee21e24819185ab936a50f0308f&account_id=personal).
- [RadioLink hiện tại bổ sung](https://chatgpt.com/library?file_id=libfile_13ca86d291cc8191bf5dfc26ab773ede&account_id=personal).
- [Release Copter-4.7.3](https://github.com/ArduPilot/ardupilot/releases/tag/Copter-4.7.3).
- [AC_PID](https://github.com/ArduPilot/ardupilot/blob/d9c5097c3d8333435712ffed86bca8ce00c4bb46/libraries/AC_PID/AC_PID.cpp).
- [AC_PID_2D](https://github.com/ArduPilot/ardupilot/blob/d9c5097c3d8333435712ffed86bca8ce00c4bb46/libraries/AC_PID/AC_PID_2D.cpp).
- [AC_AttitudeControl](https://github.com/ArduPilot/ardupilot/blob/d9c5097c3d8333435712ffed86bca8ce00c4bb46/libraries/AC_AttitudeControl/AC_AttitudeControl.cpp).
- [AC_AttitudeControl_Multi](https://github.com/ArduPilot/ardupilot/blob/d9c5097c3d8333435712ffed86bca8ce00c4bb46/libraries/AC_AttitudeControl/AC_AttitudeControl_Multi.cpp).
- [AC_PosControl](https://github.com/ArduPilot/ardupilot/blob/d9c5097c3d8333435712ffed86bca8ce00c4bb46/libraries/AC_AttitudeControl/AC_PosControl.cpp).
- [Control math/shaping](https://github.com/ArduPilot/ardupilot/blob/d9c5097c3d8333435712ffed86bca8ce00c4bb46/libraries/AP_Math/control.cpp).
- [AC_Loiter](https://github.com/ArduPilot/ardupilot/blob/d9c5097c3d8333435712ffed86bca8ce00c4bb46/libraries/AC_WPNav/AC_Loiter.cpp).
- [AP_MotorsMatrix](https://github.com/ArduPilot/ardupilot/blob/d9c5097c3d8333435712ffed86bca8ce00c4bb46/libraries/AP_Motors/AP_MotorsMatrix.cpp).
- [Thrust linearization](https://github.com/ArduPilot/ardupilot/blob/d9c5097c3d8333435712ffed86bca8ce00c4bb46/libraries/AP_Motors/AP_Motors_Thrust_Linearization.cpp).
