# Ngữ cảnh gần đây: POS WAIT, phục hồi giữ vị trí và Optical Flow

Cập nhật: 10/12/2026. Dùng để tiếp tục trao đổi hoặc chuyển sang phiên làm việc mới.

## 1. Phạm vi và yêu cầu của người dùng

- Dự án: `C:\Users\Admin\Documents\PlatformIO\Projects\droneF405`.
- Mọi thao tác ghi, sửa, xóa chỉ được thực hiện bên trong `droneF405`.
- `..\PX4-Autopilot` chỉ được đọc tham khảo, tuyệt đối không sửa hoặc xóa.
- Người dùng muốn cải thiện từng phần dựa trên PX4, giải thích ngắn gọn và sửa khi đã được yêu cầu rõ ràng.
- Chưa có yêu cầu nạp firmware hoặc thực hiện thử bay.
- Có nhiều thay đổi từ các lượt trước; phải giữ nguyên thay đổi không liên quan. Không dùng toàn bộ `git diff` để kết luận số file vừa sửa trong một lượt.

## 2. Lỗi người dùng gặp sau khi thử bản đã cải tiến

- Đang đẩy cần hoặc đang phanh thì xuất hiện POS WAIT.
- Khi lên quá khoảng 1,8 m, mất nguồn Flow; hạ xuống thì POS không tự giữ vị trí trở lại.
- Phải tắt rồi bật lại mode POS mới hoạt động.
- Người dùng cũng báo lao nhanh dễ POS WAIT. Hiện chỉ có log độ cao, chưa có log XY của chuyến thử để xác định nguyên nhân reject khi bay nhanh.

Đã kiểm tra và tái hiện lỗi logic: nhánh mất XY trong PILOT/BRAKE trước đây đặt `holdNeedsReengage=true`. Vì vậy, dù XY tốt trở lại, controller vẫn khóa cho tới khi tắt/bật POS. Cơ chế này được thêm trong quá trình bảo vệ target HOLD cũ và đã gây hồi quy đối với khả năng tự phục hồi khi đang di chuyển.

## 3. Sửa firmware gần nhất đã hoàn thành

Lượt sửa này chỉ thay đổi đúng hai file firmware:

1. `include/DroneState.h`: thêm cờ `motionRecoveryPending` trong `PositionControlState`.
2. `src/PositionController.cpp`: tách phục hồi sau mất XY trong PILOT/BRAKE khỏi cơ chế nhớ target của HOLD.

Cơ chế mới khi **chỉ mất XY**, còn các điều kiện IMU/estimator/ALT/điều khiển cơ bản vẫn tốt:

- PILOT/BRAKE mất XY: ngừng đầu ra POS, bỏ target chưa hoàn tất, bật `motionRecoveryPending`; không khóa bắt tắt/bật POS.
- Chờ XY hợp lệ liên tục tối thiểu **300 ms**, đồng thời phải có mẫu hỗ trợ ngang mới được chấp nhận tiến lên so với lúc bắt đầu xác nhận. Chỉ thời gian trôi hoặc IMU dự đoán tiếp không đủ để xác nhận.
- Khi đủ điều kiện: còn đẩy cần thì vào PILOT; đã nhả cần mà còn chuyển động thì vào BRAKE rồi giữ điểm dừng mới; đã đứng yên thì giữ vị trí hiện tại.
- Nhánh này không lưu điểm cũ để quay về, nên không áp giới hạn nhớ target 5 giây / 3 m của HOLD.
- Nếu XY chập chờn hoặc session thay đổi trong giai đoạn xác nhận, tính lại thời gian xác nhận.
- Tắt POS hoặc disarm sẽ hủy trạng thái chờ. Lỗi IMU/estimator/ALT/điều khiển cơ bản vẫn giữ chính sách yêu cầu tái kích hoạt đang có; không tự coi các lỗi đó là mất XY đơn thuần.

Không đổi gate, R, timing hoặc giới hạn độ cao Flow trong lượt sửa này.

## 4. Hành vi hiện tại: giữ điểm mới hay quay về điểm cũ?

| Trạng thái lúc mất XY | Sau khi phục hồi đủ điều kiện |
| --- | --- |
| PILOT: đang đẩy cần | Tiếp tục PILOT; khi nhả cần sẽ phanh rồi chốt điểm dừng mới. |
| BRAKE: đang phanh | Phanh tiếp dựa trên chuyển động hiện tại, rồi giữ điểm dừng mới. |
| PILOT/BRAKE nhưng đã dừng trong lúc mất | Giữ vị trí hiện tại. |
| HOLD đã ổn định | Có thể tiếp tục quay về target HOLD đã lưu, theo các giới hạn bên dưới. |

Nhánh HOLD cũ vẫn được giữ nguyên: nhớ target tối đa **5.000 ms**, chỉ cho phục hồi khi khoảng cách ước lượng tới target không quá **3 m**, đúng session và qua xác nhận **300 ms** có mẫu hỗ trợ ngang tiến lên. Hết hạn, vượt khoảng cách, target không hợp lệ, đổi session của target hoặc người lái can thiệp trong lúc HOLD bị treo có thể hủy target và yêu cầu tắt/bật POS.

Ví dụ đúng với lỗi vừa sửa: đang đẩy/phanh, mất Flow trên cao, hạ xuống và nhận lại Flow → tự phục hồi rồi giữ điểm dừng mới; không kéo về vị trí lúc mất Flow.

## 5. Flow biết vị trí cũ bằng cách nào và giới hạn ở đâu?

- MTF-02P cung cấp chuyển động ảnh; kết hợp khoảng cách tới mặt đất và thái độ để ràng buộc vận tốc ngang.
- FC dùng Flow + IMU để ước lượng vận tốc và tích lũy thành vị trí tương đối. Có thể hình dung `x += vx * dt`, `y += vy * dt`; ESKF thực tế còn dự đoán gia tốc và cập nhật hiệp phương sai.
- Flow không lưu bản đồ hay nhận diện lại một điểm A trên mặt đất như hệ thống định vị bằng bản đồ hình ảnh.
- Khi Flow mất và không có GPS hỗ trợ, IMU tiếp tục dự đoán nhưng sai số vị trí có thể tích lũy.
- Khi Flow trở lại, nó giúp sửa vận tốc; không tự xác định lại vị trí tuyệt đối để xóa hết sai số vị trí đã tích lũy.

Ví dụ: đang HOLD tại A, mất Flow rồi bị gió đẩy sang B. FC chỉ ước lượng được quãng đường A→B trong lúc mất. Nhánh quay về target cũ là quay về **tọa độ ước lượng đã lưu**, không bảo đảm trúng lại A ngoài thực tế nếu đã trôi và thiếu nguồn vị trí tuyệt đối.

Người dùng vừa hỏi và đã được giải thích điểm này. **Chưa có yêu cầu đổi toàn bộ nhánh HOLD sang chốt điểm mới**; không tự thực hiện thay đổi đó.

## 6. Các thông số Flow liên quan cần nhớ

- Flow ngắt khi vượt **1,8 m**; điều kiện nhận lại ở khâu measurement là xuống dưới **1,6 m**. Hạ tới 1,7 m vẫn có thể chưa nhận lại Flow.
- Cần tích lũy 5 cặp Flow được chấp nhận để đạt trạng thái acquired; giới hạn tuổi nguồn Flow cho điều khiển là **430 ms**.
- Nếu GPS ngang vẫn đủ điều kiện, nó có thể duy trì XY qua lúc Flow mất. Chưa có log mới để xác nhận GPS đã hoạt động thế nào trong chuyến thử vừa báo.
- Gate Flow hiện cố định **3 sigma**: tính riêng từng trục từ cùng trạng thái trước update; `ratio_i = innovation_i^2 / (3^2 * S_i)`, với `S_i = H_i P H_i^T + R_i`. Một trục fail thì reject cả cặp; không gate lại lần hai sau khi update trục đầu. Kiểm tra số học và rollback vẫn giữ.
- Đã bỏ gate Flow động. Người dùng chưa muốn thêm R thay đổi theo quality vì chỉ dùng Flow ở thấp, lên cao dùng GPS.
- Timing Flow đã thống nhất: giả định cuối cửa sổ đo ở `receipt - 24 ms`, cửa sổ dài `21 ms`, tâm ở `receipt - 34,5 ms`. Gyro lấy cùng cửa sổ; attitude/range/event dùng tâm. Đây vẫn là giả định timing cần kiểm chứng với phần cứng.
- `RANGE_DELAY_US = -6000` vẫn giữ. Phân tích log trước cho optimum toàn cục gần -4 ms, tương quan gần tương đương -6 ms và các đoạn riêng dao động khá lớn, nên chưa đủ cơ sở đổi tham số.
- Cơ chế giữ Flow pending để chờ ghép range chưa được triển khai; còn phải xét timing và giới hạn ghép 40 ms.

File chính: `include/NavigationEstimatorConfig.h`, `include/CalibrationConfig.h`, `src/NavigationMeasurements.cpp`, `src/NavigationEstimator.cpp`, `src/NavigationEskf.cpp`, `src/PositionController.cpp`.

## 7. Kiểm chứng đã chạy ở lượt sửa gần nhất

- Biên dịch ARM thành công **27/27 file nguồn** trong `src` theo cấu hình build hiện có. Đây là biên dịch object, không phải xác nhận link/nạp toàn bộ firmware.
- Test host C++ dùng code thật của estimator/controller đã qua: PILOT tự phục hồi; BRAKE phanh rồi giữ điểm dừng; đã dừng thì giữ điểm hiện tại; mất lâu hơn 5 giây và dịch xa hơn 3 m trong nhánh motion vẫn phục hồi được.
- Đã kiểm tra mẫu hỗ trợ không tiến lên thì không phục hồi; XY chập chờn/session đổi thì xác nhận lại; tắt mode/disarm hủy pending; lỗi nền không được tự phục hồi như mất XY; xử lý rollover `micros()`/`millis()`.
- Test hồi quy giữ target HOLD và GPS hỗ trợ từng kênh vẫn qua.
- Test đường measurement Flow tái hiện: 1,5 m nhận → 1,9 m ngắt → 1,7 m vẫn ngắt → 1,5 m nhận lại.
- So hash trước/sau xác nhận lượt sửa firmware chỉ thay đổi `DroneState.h` và `PositionController.cpp`, không xóa file.
- Test host được biên dịch từ stdin, output đặt trong `.pio/timestamp-check`; không thêm file test nguồn vào firmware.
- **Chưa thử bay bản sửa này.** Việc POS WAIT khi lao nhanh chưa được kết luận đã giải quyết; sửa vừa rồi giải quyết lỗi controller không tự phục hồi sau khi XY tốt trở lại.

## 8. Trạng thái và hướng tiếp tục

Yêu cầu sửa lỗi tự phục hồi PILOT/BRAKE đã hoàn thành. Lượt hiện tại chỉ yêu cầu lưu ngữ cảnh vào Markdown.

Khi tiếp tục: phân biệt rõ lỗi mất nguồn XY với lỗi controller giữ khóa sau khi nguồn đã phục hồi. Nếu người dùng muốn thay chính sách quay về điểm HOLD cũ khi chỉ có Flow, cần thống nhất hành vi đó trước khi sửa. Không tự nới gate hoặc đổi delay để chữa POS WAIT khi chưa có dữ liệu xác định nguyên nhân.
