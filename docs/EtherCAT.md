# EtherCAT servo (thử nghiệm)

Tài liệu này mô tả phần mở rộng EtherCAT trên nhánh của fork
`huyphuc92/klipper`: servo CiA 402 (ví dụ Omron 1S R88D-1SN04H-ECT) được
Klipper điều khiển như một stepper, qua một tiến trình `klipper_mcu` riêng
có gắn EtherCAT master SOEM.

> **Cảnh báo an toàn.** Servo mạnh hơn stepper rất nhiều. Khi thử lần đầu
> hãy tháo tải cơ khí, giới hạn mô-men trong servo, và nối nút E-stop cứng
> vào ngõ STO của servo. Phần mềm này chưa được thử với servo thật.

## Kiến trúc

```
klippy (host)  --queue_step-->  klipper_mcu "ecat"  --EtherCAT 1 ms-->  servo
                                 ├─ luồng lệnh Klipper (như MCU thường)
                                 ├─ ecat-mgmt: dò bus, PDO, CSP, DC, OP
                                 └─ ecat-rt: SCHED_FIFO, ghim CPU 3
```

* Phía host không thay đổi cách tính quỹ đạo: input shaper, pressure
  advance, kinematics vẫn sinh `queue_step` như với stepper ("bước ảo").
* `klipper_mcu` build với `CONFIG_WANT_ETHERCAT` thay `src/stepper.c` bằng
  `src/linux/ecat_stepper.c`: các lệnh `queue_step`, `set_next_step_dir`,
  `reset_step_clock`, `stepper_get_position`, `stepper_stop_on_trigger`
  giữ nguyên định dạng, nhưng được đẩy vào hàng đợi không khoá cho luồng
  thời gian thực.
* Luồng `ecat-rt` mỗi chu kỳ: đếm số bước đã tới thời điểm hiện tại, đổi
  sang số xung encoder (`counts = steps * encoder_resolution /
  steps_per_rotation`), ghi `607Ah Target position`, chạy máy trạng thái
  CiA 402 và trao đổi process data với servo.
* Mapping PDO được ghi rõ qua SDO (1600h/1A00h): RxPDO = 6040h, 607Ah;
  TxPDO = 603Fh, 6041h, 6064h, 60F4h, 60FDh. Chế độ 6060h = 8 (CSP).
* Distributed Clocks: SYNC0 = chu kỳ, vòng PI chỉnh pha chu kỳ Linux theo
  đồng hồ DC (mẫu chuẩn của SOEM).
* Khi bật servo, vị trí đích được đặt bằng vị trí thực của servo (không
  nhảy). Mọi lỗi (mất khung, servo báo lỗi, di chuyển khi servo chưa bật,
  ...) làm `klipper_mcu` shutdown; luồng thời gian thực cho servo Quick stop.

## Build trên Fly C5

FlyOS không có cmake nên SOEM được build bằng Makefile riêng
(`scripts/ethercat/soem.mk`).

```
cd ~/klipper
scripts/ethercat/fetch_soem.sh            # tải SOEM v2.0.1 vào lib/soem
make menuconfig KCONFIG_CONFIG=config.ecat
#   Micro-controller Architecture: Linux process
#   [*] EtherCAT servo master (replaces step/dir steppers)
#   [*] Use SOEM for real EtherCAT hardware
make KCONFIG_CONFIG=config.ecat OUT=out_ecat/
```

Kết quả:

* `out_ecat/klipper.elf`: klipper_mcu có EtherCAT (MCU "ecat")
* `out_ecat/soem/slaveinfo`: công cụ liệt kê slave của SOEM
* `make -f scripts/ethercat/soem.mk SOEM_OUT=out_ecat/soem/` còn build
  `out_ecat/soem/ecat_test` (chương trình thử giai đoạn 1)

Chạy như một dịch vụ riêng (không đụng tới `klipper-mcu` có sẵn):

```
sudo cp out_ecat/klipper.elf /usr/local/bin/klipper_ecat_mcu
sudo cp scripts/ethercat/klipper-ecat-mcu.service /etc/systemd/system/
sudo systemctl enable --now klipper-ecat-mcu
```

`klipper_mcu` chạy với `-r` (SCHED_FIFO 49, mlockall); luồng `ecat-rt`
chạy SCHED_FIFO 80 trên CPU 3 (đã `isolcpus=3 nohz_full=3`).

## Thử không cần servo (giả lập)

Đặt `interface: sim`: bus giả lập 8 servo CiA 402 (có máy trạng thái,
trễ bật servo 50 ms, báo lỗi nếu vị trí đích nhảy quá xa hoặc sai lệch bám
quá lớn). Có thể build bản chỉ có giả lập (tắt "Use SOEM") để chạy trên PC.

```
./out_ecat/klipper.elf -I /tmp/klipper_ecat_mcu      # không cần root
make -f scripts/ethercat/soem.mk SOEM_OUT=out_ecat/soem/ out_ecat/soem/ecat_test_sim
out_ecat/soem/ecat_test_sim -i sim -p 0 -t 5 -a 0.25 -f 1
```

`ETHERCAT_SIM_FAULT SLAVE=1 CODE=0x7500` giả lập servo báo lỗi.

## Thử với servo thật (giai đoạn 1)

```
sudo out_ecat/soem/slaveinfo eth0 -map         # thấy servo Omron?
sudo out_ecat/soem/ecat_test -i eth0 -e -t 60  # chỉ đo độ trễ, không bật servo
sudo out_ecat/soem/ecat_test -i eth0 -t 3600 -a 0.25 -f 0.5 -o log.csv
```

`ecat_test` dùng đúng code bus của klipper_mcu, bật servo, chạy quỹ đạo
sin `a` vòng ở `f` Hz và in độ trễ chu kỳ, số khung mất, sai lệch bám lớn
nhất, mã lỗi servo. Qua cửa: 1 giờ không mất khung, không lỗi đồng bộ.

## Cấu hình Klipper

Xem `config/sample-ethercat.cfg`.

```
[mcu ecat]
serial: /tmp/klipper_ecat_mcu
restart_method: command

[ethercat]
mcu: ecat
interface: eth0          # hoặc "sim"
#cycle_time: 0.001
#cpu: 3                  # CPU cho luồng thời gian thực (-1 = không ghim)
#priority: 80            # SCHED_FIFO, phải lớn hơn 49 của klipper_mcu
#distributed_clocks: True
#sync0_shift_us: 0
#enable_delay: 0.300     # thời gian chờ servo bật (gồm nhả phanh)
#auto_enable_on_home: True
#startup_timeout: 15

[stepper_x]
ethercat_servo: 1        # vị trí slave trên bus, 1 = servo đầu tiên
rotation_distance: 40
steps_per_rotation: 40000   # bước ảo mỗi vòng motor (0,001 mm/bước)
#encoder_resolution: 8388608  # xung mỗi vòng (Omron 1S 23 bit)
#ethercat_invert_dir: False
endstop_pin: ...         # có thể là chân trên STM32 (homing nhiều MCU)
position_endstop: 0
position_max: 300
```

Lệnh G-code:

* `ETHERCAT_STATUS`: trạng thái bus, độ trễ, từng servo (statusword, mã
  lỗi, vị trí, sai lệch bám, ngõ vào số 60FDh).
* `ETHERCAT_ENABLE [STEPPER=stepper_x]`: bật servo và chờ sẵn sàng.
* `ETHERCAT_RESET_STATS`: xoá thống kê độ trễ.
* `M84`/`SET_STEPPER_ENABLE` hoạt động như với stepper.

Servo được tự bật trước khi homing (`auto_enable_on_home`). Lệnh
`SET_STEPPER_ENABLE`, `MANUAL_STEPPER ENABLE=1` và `ETHERCAT_ENABLE` chờ
`enable_delay` sau khi bật. Nếu Klipper tự bật servo giữa một lệnh di chuyển
mà servo chưa kịp sẵn sàng, MCU sẽ báo `ecat: move while servo disabled`
(an toàn: không để servo nhảy vị trí). Hãy gọi `ETHERCAT_ENABLE` trong
`START_PRINT` hoặc homing_override.

Trạng thái có trong `printer.ethercat` (Mainsail/Fluidd/macro):
`master.state`, `master.max_latency_us`, `servos.<tên>.following_error_mm`,
...

## Giới hạn hiện tại

* Chưa thử với servo thật; mapping PDO 1600h/1A00h và thời gian bật servo
  cần kiểm tra trên Omron 1S.
* Chưa có endstop ảo từ ngõ vào servo (60FDh) và chưa bù độ trễ cố định
  giữa servo và stepper trên STM32 (giai đoạn 3).
* Một MCU "ecat" chỉ chứa servo EtherCAT (không có step/dir stepper).
* Khi `FIRMWARE_RESTART`, `klipper_mcu` khởi động lại ngay; servo dừng nhờ
  watchdog SyncManager của nó.
