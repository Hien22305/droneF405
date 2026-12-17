# Bàn giao droneF405 | 16/12/2026

## Đọc trước khi tiếp tục

Người dùng trao đổi bằng tiếng Việt, thích câu trả lời trực tiếp, có bằng chứng từ code, số dòng và log. Đây là bản tóm tắt lịch sử để tiếp tục điều tra. Chưa có yêu cầu mới cho phép sửa firmware hay nạp mạch.

**Chưa xác nhận bản RTOS nào trong hai thư mục dưới đây an toàn để bay.** Người dùng đã gặp rơi tự do sau khi cất cánh với nhánh 6.2.x. Bản cũ có hiện tượng motor tự giật ngay cả khi DISARM. Chỉ thử trên bàn tháo cánh. Không bỏ bảo vệ IMU, tăng timeout tùy tiện hoặc tự động ARM lại. Phân biệt kết quả build, mô phỏng và thử nghiệm thực tế.

## Thư mục và giới hạn làm việc

Gốc dự án Windows là `C:\Users\Admin\Documents\PlatformIO\Projects\droneF405`. Các đường dẫn dưới đây tính từ gốc. STM32F405RGT6, STM32duino, PlatformIO, FreeRTOS ARM_CM4F, tick 1 kHz, Rate 500 Hz, ESKF 19 trạng thái.

| Đường dẫn | Vai trò |
|---|---|
| `Tune RTOS/` | Nhánh đang sửa theo từng nhóm. Có dấu hiệu bản 6.2.2, gồm `catchupUsed`, CCMRAM, radio `DisplayOnly`. Header trong `Tune RTOS/Tune RTOS h/`. |
| `Tune RTOS sap final/` | Bản cũ được giải nén riêng, người dùng mô tả bay mượt nhưng còn tít/nháy. Có platformio.ini riêng. RadioLink.cpp:340 chọn `PositionWaitDebug` cho POS + WAIT/FLOW, dự kiến 120 trường UDP phía tay cầm. Kiểm tra cả bộ giải mã tay cầm nếu cần xác nhận dữ liệu thực nhận. |
| `Tune Kalman 19/` | Mốc đối chứng ESKF19 chạy loop. Người dùng từng nạp lại trên cùng ESC và dây, hết nháy. |
| `Dshot RTOS/` | Bản lưu DShot cũ. Đối chiếu nội dung trước khi xác định phiên bản. |
| `data/`, `logs/`, `CSV/` | CSV Serial, log Serial thô, dữ liệu tune qua tay điều khiển. Schema thay đổi theo thời gian. |

Giới hạn đã chốt là chỉ chỉnh nhánh `Tune RTOS` khi được yêu cầu. Không đụng `src`, `include`, ini gốc, tay điều khiển hoặc sửa bản giải nén nếu chưa có chỉ định. Giữ thuật toán và hệ số ESKF/PID/Mixer/DShot. Trước thay đổi lớn cần backup đã kiểm tra. Không tạo ZIP mỗi lần thử nhỏ, ưu tiên giữ mốc ổn định. Không xóa thay đổi có sẵn hoặc tự reset Git.

## Trả lời đúng câu hỏi cuối về lịch sử

**CSV cuối trước khi quay về Nhóm 1 là `data/RTOS-COM4-20261213-131345.csv`.** Ngay sau khi gửi file, người dùng báo có lúc hai motor cùng nháy, cùng tít và PB7 nháy ngay sau nạp. Sau đó mới yêu cầu hoàn nguyên và thử lại từng nhóm. CSV không tự chứng minh âm thanh hoặc chuyển động thực.

- `20261213-093740` và `095326` — bản không nháy nhưng mất độ cao, không ARM được.
- `20261213-125626` — đã chạy lại, nháy/tít nhiều hơn, khởi động lệch. Đây là file đối chiếu gần nhất trước 13:13:45.
- `20261213-140009` — đã quay lại và tiến đến Nhóm 3, điều tra ARM chậm. Nhóm 1 không ghi log theo yêu cầu lúc đó.
- Đính chính câu trả lời trước đã nhầm `20261214-173537` là mốc trước hoàn nguyên. File này thuộc 6.2.2 ngày hôm sau.
- Khi bàn giao còn thấy `data/RTOS-COM4-20261214-214233.csv` có trường `pkt`, `dma`, `stopEvt`, `disarmEvt`, `sync`. Chưa xác nhận firmware, tình huống hoặc triệu chứng của lượt này. Không gán cho bản nào chỉ dựa vào tên.

## Lịch sử hai đợt chuyển RTOS

Git có `6bff8b5` ESKF19, `b92680f` Nhóm 2, `420f0d2` Nhóm 3, `6c1e2e9` Nhóm 4, `c8434c4` Nhóm 5, `3e9096a` Nhóm 6, `a213578` RTOS còn lỗi DShot. Đây là đợt đầu. HEAD không đại diện đầy đủ cho các bản thử lại sau đó.

Đợt làm lại ngày 13/12 có các ZIP trong `Tune RTOS/` cho Nhóm 1, 2, 3 stable, 4, `Backup-Group5-before-6_1-20261213.zip` và `Backup-Group6_2_1-before-CCM-20261214.zip`. ZIP cuối là **trước CCM**, không phải snapshot chính xác của 6.2.1 sau CCM. Không thấy ZIP riêng 6.1 và 6.2. Có thêm `Drone RTOS sắp final.zip` cần so sánh trước khi dùng.

- Nhóm 1–2 chạy được. Nhóm 3 lỗi ARM chậm, cải thiện sau sửa BMP388. Nhóm 4 từng mất độ cao, sau sửa người dùng báo chạy ổn, không tít và khởi động đồng đều.
- Nhóm 5 có rung ALT/POS, I2C timeout và chập chờn radio. Chuyển sang DisplayOnly, chỉnh I2C. Người dùng từng thấy Wi-Fi tay cầm liên quan mất sóng, chưa kết luận nguyên nhân.
- Nhóm 6 tách Rate, predictor nhanh và Delayed ESKF. Tần số Rate ổn định hơn nhưng xuất hiện lỗi tuổi báo cáo. Nhánh 6.2.1 + CCM và 6.2.2 đều có báo cáo ngắt ga khi bay. Một lần cất cánh khoảng 2 giây, cao khoảng 30 cm rồi rơi. Không thấy reboot, tiếng khởi động ESC hoặc mất dữ liệu tay cầm. Có thể ARM lại bằng thao tác cần khi công tắc vẫn bật. Độ cao sau rơi có lúc mất, âm hoặc về 2 cm. Không biết trạng thái chính xác trước khi rơi.

## Hai sự cố cần tách riêng

**A. Motor tự nháy ở bản cũ.** Từng nháy 0,2–0,3 giây, có tiếng tít/lọc cọc, ngẫu nhiên một hoặc hai motor, có hoặc không có tay điều khiển, cả khi DISARM. PB6–PB9, TIM1, DMA2 Stream 5 Channel 6. DShot 8 kHz. Bản ban đầu ISR từng chiếm khoảng 48% CPU theo chẩn đoán cũ. Đã thử nhiều thay đổi DMA/buffer và rollback, chưa có bằng chứng dạng sóng xác nhận nguyên nhân. Giá trị packet hoặc ga phần mềm bằng 0 không chứng minh xung thực tế. Không kết luận lỗi FIFO, CRC, GPIO hoặc ESC chỉ dựa vào tiếng tít.

**B. Ngắt ga khi bay ở 6.2.x.** Có đường lỗi phần mềm tái hiện được khi đứng yên. Chưa có log đồng bộ lúc rơi. Không quy nguyên nhân chắc chắn cho ESKF, DShot, radio hoặc nguồn.

### Đường lỗi trong Tune RTOS 6.2.2

1. `main.cpp:71–82` đọc IMU, gọi NavigationRuntime, FlightManager, PositionController, AttitudeController rồi EscDshot. Nhóm 5 từng gọi NavigationEstimator đồng bộ. Điều kiện kiểm tra IMU đã có từ ESKF19, nguồn cấp trạng thái đổi khi tách task.
2. `AppExchange.cpp:57` FIFO 16 mẫu. `AppTasks.cpp:443–519` xử lý từng mẫu rồi công bố báo cáo. `NavigationRuntime.cpp:148` lấy thời điểm mẫu IMU gốc. Tuổi báo cáo gồm thời gian đợi và xử lý, khác với thời gian chạy CPU và độ trễ fusion chủ đích 140 ms.
3. `NavigationRuntime.cpp:26,159–170,244–250` giới hạn 10.000 µs. Báo cáo mới quá hạn hoặc đồng bộ thất bại có thể gọi latchFailure. Không có báo cáo mới mà tuổi vượt ngưỡng cũng làm đầu ra mất hiệu lực. Cờ lỗi đã chốt cần DISARM và chuỗi dữ liệu hợp lệ khoảng 1 giây để phục hồi. Predictor có thể còn giá trị nhưng góc, Z, XY bị đánh dấu không hợp lệ. Không đồng nghĩa ma trận ESKF bị xóa.
4. `FlightManager.cpp:34–41,284–289` kiểm tra cả rawHealthy, attitudeHealthy, healthy và tuổi IMU. Khi thất bại gọi forceDisarm. `AttitudeController.cpp:175–181` reset và `EscDshot.cpp:81–95` gửi 0. Mất riêng heightValid có nhánh dự phòng ở FlightManager.cpp:95. Còn các đường khác như phát hiện lật, công tắc ARM, failsafe và nhận diện chạm đất.
5. `NavigationEstimator.cpp:1750` bắt đầu tích lũy drag khi đủ điều kiện và cao trên 0,3 m. Còn điều kiện Flow/GPS trước fusion. Ngưỡng này đã có từ ESKF19. Chưa chứng minh liên quan vụ rơi.

### Log đối chiếu

Tên đầy đủ theo mẫu `data/RTOS-COM4-YYYYMMDD-HHMMSS.csv`. Mỗi cửa sổ khoảng 0,5 giây.

| Mốc | Kết quả |
|---|---|
| 13/12 18:37:09 | Khoảng 435,8 Hz, 15.738 vòng trễ |
| 13/12 18:58:38 | Trung bình 500 Hz, 12.133 vòng trễ |
| 13/12 19:36:43 | 46/81 cửa sổ quá 10 ms, đỉnh 12.527 µs, trước CCM |
| 14/12 17:21:05 | 6.2.1 + CCM, 3/70 quá hạn, đỉnh 10.510 µs, Idle 2,47%, ARM tại bàn khoảng 15 giây |
| 14/12 17:35:37 | 6.2.2, 26/110 quá hạn, đỉnh 12.499 µs, Idle 1,84%, toàn bộ armed=0 và rcMax=UINT32_MAX. Sau đó người dùng báo đã bắt sóng và bay trong lượt khác |

Ba log cuối đều không rớt IMU và Rate không trễ theo bộ đếm. Cả 75 cửa sổ quá hạn đều có bit 1 trong mặt nạ `arm_block_seen & 1` và không có lần cập nhật PID. Đây là các tín hiệu liên quan cùng đường code. **Không cửa sổ nào trong số đó ghi được sự cố khi đang bay.** FIFO đỉnh 2–3 mẫu có 0/131 cửa sổ quá hạn, 4 mẫu có 53/108, 5 mẫu có 22/22. Đây là cực đại theo cửa sổ, không được cộng các đỉnh như thể thuộc cùng một mẫu. Xem cả raw_line, gate, pred, est, imuErr, fifo, armed và pidGap. taskPm tính cả IRQ vào task bị ngắt.

### Thay đổi gần nhất và hướng điều tra

6.2.2 sửa `AppTasks.cpp:451–509` về nhường CPU ở mốc 8/12 ms và `NavigationEstimator.cpp:1915–1932` về hoãn fusion một lượt khi tồn đọng. Build và thử logic điều kiện trên host đã qua. Kết quả thực tế chưa giải quyết lỗi. Hai lần đo khác điều kiện radio và ARM. Người dùng không muốn quay lại 6.2.1 chỉ để thử bay. Chưa triển khai 6.2.3.

Ưu tiên tiếp theo nếu người dùng đồng ý sửa là lưu nguyên nhân đầu tiên khi chuyển armed từ 1 sang 0, kèm thời điểm, trạng thái công tắc/link, IMU thô, góc, Z, tuổi report, sequence, FIFO và lý do latch. Giữ bản ghi qua các chu kỳ sau, xuất chậm ngoài Rate. Tách thời gian chờ mẫu, xử lý và công bố. Kiểm thử quá tải, dữ liệu lỗi và phục hồi trên bàn. Không coi việc nới timeout là bằng chứng đã sửa được lỗi.

## Bộ nhớ và lệnh làm việc

CCM chỉ cấu hình trong `Tune RTOS` bằng ldscript_ccm.ld, CcmRam.h và preinit trong main.cpp. CCM chứa dữ liệu CPU, stack ESKF/Idle, lịch sử và hàng đợi. DMA và stack tiếp xúc ngoại vi vẫn ở SRAM chính. Không đặt code hoặc con trỏ buffer DMA sang CCM. SRAM tĩnh từ 118.988 xuống 55.856 byte ở 6.2.1 + CCM, CCM dùng 63.280/65.536 byte. 6.2.2 build gần nhất dùng SRAM 55.860 byte, Flash 210.404 byte. Clean build từng có cảnh báo Newlib từ STM32duino FreeRTOS. Chưa cắt stack. Không coi SRAM trống là CPU rảnh.

Chạy từ gốc droneF405 trong PowerShell. Các lệnh sau chỉ build hoặc đọc Serial, không tự nạp.

~~~powershell
pio run -d "Tune RTOS" -e rtos_f405
pio run -d "Tune RTOS sap final" -e rtos_f405
pio device monitor -d "Tune RTOS" -p COM4 -b 115200 --dtr 1 -f rtos_csv
~~~

Nếu pio không có trong PATH, thay bằng `& C:\Users\Admin\.platformio\penv\Scripts\platformio.exe`. Dùng tên thư mục build không dấu vì ARM GCC từng lỗi đường dẫn. Kiểm tra git status và diff theo phạm vi trước khi sửa. Không giả định firmware đang nạp trên mạch trùng với bản đang mở trên đĩa.
