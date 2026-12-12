# EtherCAT servo (thử nghiệm)

Tài liệu này mô tả phần mở rộng EtherCAT trên nhánh của fork
`huyphuc92/klipper`: servo CiA 402 (ví dụ Omron 1S R88D-1SN04H-ECT) được
Klipper điều khiển như một stepper, qua một tiến trình `klipper_mcu` riêng
có gắn EtherCAT master SOEM.

> **Cảnh báo an toàn.** Servo mạnh hơn stepper rất nhiều. Khi thử lần đầu
> hãy tháo tải cơ khí, giới hạn mô-men trong servo, và nối nút E-stop cứng
> vào ngõ STO của servo. Phần backend SOEM dựa trên trình tự đã chạy được ở
> giai đoạn 1 (phase1/ecmove.c) nhưng bản tích hợp vào Klipper chưa chạy
> trên servo thật.

## Kiến trúc

```
klippy (host)  --queue_step-->  klipper_mcu "ecat"  --EtherCAT 1 ms-->  servo
                                 ├─ luồng lệnh Klipper (như MCU thường)
                                 ├─ ecat-mgmt: dò bus, PDO, CSP, DC, OP (rồi thoát)
                                 └─ ecat-rt: SCHED_FIFO, ghim CPU 3; PDO mỗi chu kỳ,
                                    sau đó 1 datagram SDO/ESC/AL status nếu cần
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
* Dùng PDO mặc định của Omron 1S (đã kiểm chứng ở giai đoạn 1):
  RxPDO 1701h (12 byte: 6040h, 607Ah, 60B8h, 60FEh),
  TxPDO 1B01h (28 byte: 603Fh, 6041h, 6064h, 6077h, 60F4h, 60B9h, 60BAh,
  60BCh, 60FDh).
* Khởi động bus theo đúng trình tự giai đoạn 1: PRE-OP → `ecx_readstate`
  → đọc SDO "mồi" 6041h → nếu servo đang lỗi (ví dụ lỗi 83) thì xung
  6040h = 0x80 qua SDO → ghi 6060h = 8 (CSP) và đọc lại → DC → SYNC0 1 ms
  → SAFE-OP → OP.
* Distributed Clocks: SYNC0 = chu kỳ, khung gửi 50 µs sau SYNC0, bộ chỉnh
  pha giống ecmove.c (đã chạy soak 30 phút, 0 lỗi WKC).
* Tắt servo luôn theo trình tự đã kiểm chứng: 0x07 (disable operation,
  servo hãm và đóng phanh) trong 50 ms rồi 0x00 (disable voltage). Áp dụng
  cho M84, shutdown của Klipper, `FIRMWARE_RESTART`, `systemctl stop`
  (SIGTERM) và khi mất liên lạc với klippy. Sau đó bus mới về INIT, nên
  không còn lỗi 83 do dừng khung đột ngột.
* Khi bật servo, vị trí đích được đặt bằng vị trí thực của servo (không
  nhảy). Lỗi khi servo đang chạy (mất khung, servo báo lỗi, di chuyển khi
  servo chưa bật, ...) làm `klipper_mcu` shutdown; luồng thời gian thực cho
  servo Quick stop. Riêng việc chưa kết nối được servo (xem mục "Servo chưa
  kết nối / chưa cấp nguồn") chỉ là cảnh báo.

## Cài lên Fly C5

### 1. Build klipper_mcu "ecat"


FlyOS không có cmake nên SOEM được build bằng Makefile riêng
(`scripts/ethercat/soem.mk`).

```
git clone -b claude/project-thread-dwhxcq https://github.com/huyphuc92/klipper ~/klipper-ecat
cd ~/klipper-ecat
scripts/ethercat/fetch_soem.sh            # tải SOEM v2.0.1 vào lib/soem
printf 'CONFIG_MACH_LINUX=y\nCONFIG_WANT_ETHERCAT=y\n' > config.ecat
make KCONFIG_CONFIG=config.ecat OUT=out_ecat/ olddefconfig
make KCONFIG_CONFIG=config.ecat OUT=out_ecat/
make -f scripts/ethercat/soem.mk SOEM_OUT=out_ecat/soem/   # công cụ thử
```

(`make menuconfig KCONFIG_CONFIG=config.ecat` cũng được: chọn "Linux
process" và bật "EtherCAT servo master".)

Kết quả:

* `out_ecat/klipper.elf`: klipper_mcu có EtherCAT (MCU "ecat")
* `out_ecat/soem/slaveinfo`: công cụ liệt kê slave của SOEM
* `make -f scripts/ethercat/soem.mk SOEM_OUT=out_ecat/soem/` còn build
  `out_ecat/soem/ecat_test` (chương trình thử giai đoạn 1)

### 2. Chạy như một dịch vụ riêng

Không đụng tới `klipper-mcu` có sẵn (`/usr/local/bin/klipper_mcu`):

```
sudo cp out_ecat/klipper.elf /usr/local/bin/klipper_ecat_mcu
sudo cp scripts/ethercat/klipper-ecat-mcu.service /etc/systemd/system/
sudo systemctl enable --now klipper-ecat-mcu
```

`klipper_mcu` chạy với `-r` (SCHED_FIFO 49, mlockall); luồng `ecat-rt`
chạy SCHED_FIFO 80 trên CPU 3 (đã `isolcpus=3 nohz_full=3`).

Không chạy `ecat_test`/`ecmove` cùng lúc với dịch vụ này: chỉ một master
được dùng eth0.

### 3. Phần host (klippy)

FlyOS dùng klippy riêng ở `/root/klipper` (không phải git). Có hai cách:

* Cài module vào klippy của FlyOS (giữ nguyên bản FlyOS, chỉ thêm
  `extras/ethercat.py` và sửa nhỏ `stepper.py`, `extras/stepper_enable.py`;
  file gốc được giữ lại với đuôi `.orig-ethercat`):

  ```
  python3 scripts/ethercat/install_host.py /root/klipper/klippy --dry-run
  python3 scripts/ethercat/install_host.py /root/klipper/klippy
  sudo systemctl restart klipper
  # gỡ: python3 scripts/ethercat/install_host.py /root/klipper/klippy --revert
  ```

* Hoặc chạy klippy từ bản clone của fork (đổi đường dẫn trong dịch vụ
  klipper).

Script đã thử với `stepper.py` lấy từ board (bản Dec 2025).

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
#host_timeout: 5         # mất liên lạc klippy quá 5 s khi servo đang bật
                         # thì MCU tắt servo và shutdown (0 = không kiểm tra)
#cpu: 3                  # CPU cho luồng thời gian thực (-1 = không ghim)
#priority: 80            # SCHED_FIFO, phải lớn hơn 49 của klipper_mcu
#distributed_clocks: True
#sync0_shift_us: 0
#enable_delay: 0.300     # thời gian chờ servo bật (gồm nhả phanh)
#auto_enable_on_home: True
#startup_timeout: 15
#sim_slaves: 0           # số servo giả lập nối thêm sau các servo thật
#log_dir:                # thư mục ghi log CSV tự động mỗi lần in
#log_interval: 0.1       # chu kỳ ghi log (giây)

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
* `ETHERCAT_LOG [FILE=...]` / `ETHERCAT_LOG STOP=1`: ghi log CSV bằng tay
  (khi có `log_dir` thì mỗi lần in tự ghi một file).
* `ETHERCAT_SIM_FAULT SLAVE=n CODE=0x7500`: giả lập lỗi ở servo giả lập.
* `ETHERCAT_SDO_READ/WRITE/SAVE`, `ETHERCAT_TUNE AXIS=X`,
  `ETHERCAT_DIAG_HISTORY`, `ETHERCAT_ESC_COUNTERS`: đọc/ghi tham số drive,
  tự chỉnh gain, chẩn đoán khung trễ phía drive, xem
  [EtherCAT_Tuning.md](EtherCAT_Tuning.md).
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

## Kiểm tra qua cửa giai đoạn 2 (motor không tải)

1. `ETHERCAT_STATUS`: `state=op`, `realtime=True`, `lost_frames=0`.
2. `ETHERCAT_ENABLE` rồi `FORCE_MOVE STEPPER=stepper_x DISTANCE=10
   VELOCITY=10` và `DISTANCE=-10`: trục quay đúng chiều và đúng quãng
   đường (10 mm = 10/rotation_distance vòng).
3. `SET_KINEMATIC_POSITION X=100` rồi vài lệnh `G1 X...`.
4. Macro chạy 1000 lần di chuyển rồi về vị trí ban đầu; so `position`
   trong `ETHERCAT_STATUS` trước và sau (lệch tối đa vài xung).
5. `sudo systemctl stop klipper` khi servo đang bật: sau `host_timeout`
   giây servo phải tắt (MCU báo `ecat: lost contact with klippy`).
6. `sudo systemctl stop klipper-ecat-mcu` khi servo đang bật: servo tắt
   êm, lần khởi động sau không có lỗi 83.

## Chạy thử in với 1 servo (chạy khô)

Mục đích: in G-code thật từ slicer qua Klipper, để thử gần như toàn bộ
phần mềm khi mới có 1 servo. File mẫu: `config/sample-ethercat-dryrun.cfg`.

* Trục X là servo thật (slave 1). Y, Z và extruder là servo giả lập trong
  chính tiến trình klipper_mcu "ecat" (`sim_slaves: 3` → slave 2, 3, 4).
  Servo giả lập đi qua đúng đường dữ liệu như servo thật (hàng đợi bước,
  CiA 402, chu kỳ 1 ms, sai lệch bám), chỉ thiếu phần khung EtherCAT.
* `[ethercat_sim]` giả lập heater, thermistor và quạt: chân
  `ecatsim:<tên>` và `sensor_type: ethercat_sim`. Nhiệt độ theo mô hình
  nhiệt đơn giản (`sim_power`, `sim_heat_capacity`, `sim_heat_loss`) nên
  `M109`/`M190`, PID và verify_heater chạy như thật (hotend lên 210 °C
  khoảng 1 phút).
* Không có công tắc home: `G28` (homing_override) bật servo rồi đặt vị trí
  X=150 Y=150 Z=0. `[ethercat_sim]` phải đứng trước `[heater_bed]` và
  `[fan]` trong file.
* Không dùng STM32. Muốn dùng driver step trên STM32 cho Y hoặc Z (có thể
  chưa gắn động cơ), thêm `[mcu stm32]` và chép section stepper cũ vào.
* Mỗi lần in ghi một file `ecat_<ngày giờ>_<tên file>.csv` trong
  `log_dir`: sai lệch bám hiện tại và lớn nhất trong mỗi 0,1 s, mô-men,
  độ trễ bus, số khung mất. In xong, màn hình console báo sai lệch bám
  lớn nhất của từng trục.

Các bước trên Fly C5:

1. Lưu lại `printer.cfg` cũ (`cp printer.cfg printer.cfg.bak`), chép
   `config/sample-ethercat-dryrun.cfg` thành `printer.cfg`. Sửa
   `rotation_distance` của X theo cơ khí thật nếu cần.
2. Tháo tải khỏi trục motor X (motor quay tự do), khởi động lại Klipper.
3. `G28`, rồi `JOG_X KHOANG=50 LAN=3 TOC_DO=100` để chạy thử servo X.
4. Slice một khối 20 mm (máy 300×300, đầu phun 0,4, PLA), tải file lên
   Fluidd/Mainsail và bấm in. Theo dõi `ETHERCAT_STATUS` và file CSV.
5. Xong thì chép lại `printer.cfg.bak`.

Jog trên màn hình Fly C5 (KlipperScreen): bấm **Home** (Home All) trước,
sau đó màn **Move** jog được X (servo thật), Y và Z (giả lập) như máy in
thường. Các macro `SERVO_ON`, `SERVO_OFF`, `SERVO_STATUS`, `JOG_X` hiện ở
màn **Macros**. `SERVO_OFF` (M84) tắt servo; muốn jog lại thì `G28` lại.

## Servo chưa kết nối / chưa cấp nguồn

Servo chưa cấp nguồn, đứt cáp EtherCAT hoặc bus không lên được OP **không
làm Klipper shutdown** nữa:

* Klipper vẫn ở trạng thái Ready. Bus ở trạng thái `offline` và
  `klipper_mcu` tự thử kết nối lại mỗi 3 giây. Khi đủ servo, bus tự lên OP
  và có thông báo `EtherCAT: all servo drives connected`.
* Cảnh báo nêu rõ trục nào chưa kết nối, ví dụ
  `EtherCAT servo not connected: stepper_z (drive 3), extruder (drive 4).
  Check drive power and EtherCAT cable (only 2 of 4 drives found)`.
  Các servo nối thành chuỗi, nên một servo mất nguồn thì mọi servo phía sau
  nó cũng không thấy được: servo đầu tiên trong danh sách là chỗ cần kiểm
  tra trước. Cảnh báo hiện ở console (dòng `!!`, KlipperScreen hiện popup)
  và trong mục cảnh báo của Mainsail / Fluidd (`configfile.warnings`), tự
  mất khi servo đã kết nối. `ETHERCAT_STATUS` cũng in ra lý do.
* Trong lúc chưa kết nối: `G28`, `ETHERCAT_ENABLE`/`SERVO_ON` và việc bắt
  đầu / tiếp tục in (`SDCARD_PRINT_FILE`, `M24`, nút In của Mainsail /
  KlipperScreen) đều bị từ chối với cảnh báo trên. Vẫn xem được danh sách
  file. Chỉ khi lệnh di chuyển vượt qua được các kiểm tra này (ví dụ
  `FORCE_MOVE`) thì `klipper_mcu` mới shutdown
  (`ecat: move on EtherCAT servo that is not connected`).
* Mất kết nối khi **không có trục nào đang chạy** (máy đứng yên, kể cả
  servo đang giữ): servo được tắt, bus về `offline`, Klipper chạy `M84`
  (mất trạng thái home) và cảnh báo như trên. Cấp nguồn lại thì tự kết nối,
  chỉ cần `G28` lại.
* Mất kết nối khi **đang chạy / đang in** vẫn là shutdown như trước.
* `get_status` của `[ethercat]` có thêm `connected`, `missing_servos`,
  `offline` (lý do, số servo tìm thấy / cần) và `warning`.

Thử bằng giả lập: `ETHERCAT_SIM_POWER SLAVE=3 ON=0` tắt nguồn servo giả lập
số 3 (`ON=1` bật lại). Biến môi trường `ECAT_SIM_OFF=0x4` khi chạy
`klipper_mcu` để khởi động với servo giả lập số 3 đã tắt.

## Lỗi 83.03 (Communications Synchronization Error)

Drive Omron 1S báo 83.03 khi lỡ khung so với SYNC0 nhiều chu kỳ liên tiếp,
vượt `2200h` (Communications Error Setting, mặc định 1, tức lỡ 2 chu kỳ liền
là lỗi). Trên Fly C5 (kernel không phải PREEMPT_RT) thỉnh thoảng có đỉnh trễ
tới ~800 µs. Cách xử lý đã thử:

* Tạm tăng `cycle_time: 0.002`.
* Đặt `2200h = 3` và lưu vào EEPROM bằng `ecat_sdo` (build bằng
  `soem.mk`), khi `klipper-ecat-mcu` đang dừng:
  `ecat_sdo eth0 --read`, `ecat_sdo eth0 --write 3`, rồi tắt/bật nguồn drive
  (giá trị chỉ có hiệu lực sau khi drive khởi động lại). Trả về mặc định:
  `--write 1`.

## Kinh nghiệm vận hành trên Fly C5

* **Không đọc/ghi đĩa nặng trên board khi bus EtherCAT đang chạy**, nhất là
  khi đang in: nén file (tar/gzip), `git clone/pull`, build firmware,
  chép file lớn. Ngày 12/12/2026, nén một file sao lưu 72 MB và git clone
  trên board (máy đứng yên, chu kỳ 1 ms) làm luồng realtime trễ tới 12,7 ms
  (468 khung trễ, 13 khung liên tiếp), Klipper báo "frames lost" và
  shutdown, drive ghi lỗi FF83 (mất đồng bộ) vào `10F3h`. Nguyên nhân gốc
  (I/O eMMC hay page fault của luồng realtime) chưa rõ.
* Cách làm an toàn: dừng `klipper` và `klipper-ecat-mcu` trước khi build,
  sao lưu hay cập nhật; hoặc làm các việc đó trên máy khác rồi chỉ chép
  binary/file nhỏ lên board.
* Sau sự cố, `ETHERCAT_DIAG_HISTORY` và `ETHERCAT_ESC_COUNTERS` cho biết
  drive đã thấy gì (xem [EtherCAT_Tuning.md](EtherCAT_Tuning.md)).

## Vì sao không dùng "chân ảo"

Có thể khai báo chân ảo (`step_pin: ecat:ecat0_step`) để không phải sửa
`stepper.py`, nhưng khi đó vẫn phải giả lập GPIO trong
`src/linux/gpio.c`, và không có chỗ để báo thời gian chờ bật servo (nhả
phanh) cho klippy. Cách hiện tại chỉ sửa vài dòng ở host và
`install_host.py` áp các sửa đó tự động.

## Giới hạn hiện tại

* Bản tích hợp vào Klipper chưa chạy trên servo thật.
* Chưa có endstop ảo từ ngõ vào servo (60FDh) và chưa bù độ trễ cố định
  giữa servo và stepper trên STM32 (giai đoạn 3).
* Một MCU "ecat" chỉ chứa servo EtherCAT (không có step/dir stepper).
* Chế độ nửa thật nửa giả lập (`sim_slaves` với `interface: eth0`) mới
  chạy thử ở chế độ giả lập hoàn toàn, chưa chạy với servo thật.
