# Mã nguồn UAV mini theo lưu đồ tuần 9

| Thư mục | Nội dung | Hình |
|---|---|---|
| `common/` | Thuật toán drone, C thuần: gói tin, tư thế, PID + mixer, máy trạng thái | 3, 5, 6, 7 |
| `drone/` | Firmware ESP32-C3 (ESP-IDF 5.3): driver + 4 task FreeRTOS | 1, 2, 5, 6, 7 |
| `handset/` | Thuật toán tay cầm, C thuần, chưa có driver STM32 | 4 |
| `sim/` | Mô hình vật lý để thử vòng kín | |
| `test/` | Kiểm thử trên PC | |

Mọi ngưỡng và hệ số PID nằm trong `common/include/fc_config.h`. Sơ đồ chân nằm trong `drone/main/board.h`.

## Chạy kiểm thử trên PC (cần gcc)

    sh test/run.sh

## Biên dịch firmware (ESP-IDF 5.3, mở "ESP-IDF PowerShell", vào thư mục drone)

Phần cứng thật:

    idf.py -B build_hw -D SDKCONFIG=build_hw/sdkconfig build
    idf.py -B build_hw -p COM5 flash monitor

Wokwi (VS Code + extension Wokwi, biên dịch xong bấm F1 > "Wokwi: Start Simulator"):

    idf.py -B build_wokwi -D SDKCONFIG=build_wokwi/sdkconfig -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.wokwi" build

Dùng ngưỡng failsafe tuần 12: `idf.py -B build_hw menuconfig` > UAV mini > bật "Dung nguong failsafe tuan 12".

## Thử trên Wokwi

Wokwi không có GY-801 và CC1101 nên bản này dùng MPU6050, còn tay cầm là 3 chiết áp + nút nhấn chạy đúng mã `handset/`.

1. Để chiết áp Ga, Roll, Pitch ở giữa. Chờ log báo `BOOT -> DISARMED`.
2. Bấm nút xanh: `ARMED`. Vặn Ga lên trong 10 s: ga tăng dần, `FLYING`, 4 LED sáng.
3. Đưa Ga về giữa để giữ ga. Vặn Roll: LED M1/M4 và M2/M3 sáng lệch nhau.
4. Giữ nút đỏ: sau 1 s `FAILSAFE`, sau 2 s `LAND`. Bấm nút vàng khi đang `FLYING`: `LAND`.
5. Vặn chiết áp Pin xuống dưới 3,3 V quá 2 s: `LAND`.
6. Sửa góc hoặc gia tốc trên MPU6050 để thử lật quá 60 độ.

## Trước khi gắn cánh quạt (bắt buộc)

1. Trục IMU: xem cột `roll`, `pitch` trong log. Nghiêng drone sang phải thì roll phải dương; chúi mũi xuống thì pitch phải dương; xoay sang phải thì yaw tăng. Sai thì sửa `MAP_G`, `MAP_A` trong `drv_imu.c`.
2. Motor: ARM, tăng ga nhẹ. Nghiêng drone sang phải thì M2, M3 (bên phải) phải quay nhanh hơn.
3. Chiều quay: M1, M3 cùng chiều; M2, M4 chiều ngược lại. Khi vặn yaw phải thì M2, M4 nhanh hơn và thân phải xoay phải; sai thì đảo cả 4 chiều quay cùng cánh.
4. Chỉnh PID trên giá 1-DOF. Bộ số hiện tại chỉ mới chỉnh trên mô hình.
5. Đo ga hover thật rồi sửa `FC_THR_HOVER`.

## Đưa handset/ vào STM32CubeIDE

Thêm `handset/*.c`, `common/src/protocol.c` và hai thư mục include vào project, rồi viết 4 hàm của `rc_port_t`:

| Hàm | Việc cần làm trên STM32F401 |
|---|---|
| `read_inputs` | Chép bộ đệm ADC+DMA 12 bit và mức 2 nút nhấn |
| `rf_send` / `rf_recv` | CC1101 qua SPI, nạp đúng bảng trong `common/include/cc1101_config.h` |
| `draw` | Vẽ TFT, dùng DMA để không làm chậm nhịp 20 ms |

Gọi `rc_app_step(&app, HAL_GetTick())` đều mỗi 20 ms.
