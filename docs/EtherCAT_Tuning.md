# Tuning servo EtherCAT từ Klipper

Tài liệu này mô tả phương án và các lệnh để chỉnh tham số (gain) servo
EtherCAT ngay từ Klipper, không cần Sysmac Studio. Viết cho drive Omron
R88D-1SN04H-ECT (dòng 1S); drive khác cần bảng object khác.

> Trạng thái: code đã chạy trong mô phỏng (`interface: sim`), **chưa chạy
> trên servo thật**. Xem mục "Trước khi chạy trên máy thật".

## Phương án 3 lớp

1. **Đọc/ghi tham số drive khi Klipper đang chạy** (`ETHERCAT_SDO_READ`,
   `ETHERCAT_SDO_WRITE`, `ETHERCAT_SDO_SAVE`). Nền tảng cho mọi việc khác,
   ví dụ đặt `2200h` (Communications Error Setting).
2. **`ETHERCAT_TUNE AXIS=X`**: Klipper tự chạy trục qua lại, dùng bộ ước
   lượng quán tính có sẵn trong drive, rồi tăng gain từng nấc và đo sai
   lệch bám / mô-men ở mỗi nấc, dừng khi thấy rung, lùi lại một nấc, ghi
   báo cáo CSV.
3. **Sau này: feedforward** (mục cuối). Klipper biết trước quỹ đạo nên có
   thể gửi trước vận tốc/mô-men cho drive.

Chọn dùng chức năng có sẵn của drive (ước lượng quán tính `3B80h`, cấu trúc
gain 2 bậc tự do của 1S) thay vì tự viết thuật toán PID từ đầu: drive đã
làm vòng dòng/vận tốc ở tần số cao, Klipper chỉ điều phối và đo.

## Cách hoạt động bên trong

* SDO (mailbox CoE), đọc thanh ghi ESC và kiểm tra trạng thái slave đều do
  luồng realtime `ecat-rt` làm, ngay sau khung chu kỳ: mỗi chu kỳ tối đa
  một datagram ngắn (FPRD/FPWR, timeout 300 µs), máy trạng thái CoE
  upload/download tự viết (`soem_mbx_cycle` trong `ecat_bus_soem.c`). Chỉ
  một luồng dùng card mạng nên khung chu kỳ không bao giờ phải chờ. Một
  SDO mất khoảng 4–6 chu kỳ. Luồng lệnh của klipper_mcu không bị chặn:
  host gửi `ecat_sdo_request` rồi hỏi kết quả bằng `ecat_sdo_query` mỗi
  5 ms. Luồng `ecat-mgmt` chỉ đưa bus lên OP rồi thoát.
* Mỗi lần chỉ một SDO; giá trị tối đa 4 byte (đủ cho mọi tham số gain).
* Luồng realtime cộng dồn thống kê mỗi chu kỳ (sai lệch bám 60F4h và mô-men
  6077h: số mẫu, trung bình, RMS, min, max) cho từng trục. Lệnh
  `ecat_servo_stats` lấy thống kê từ lần gọi trước và bắt đầu cửa sổ mới.
  Nhờ vậy đo đủ mọi chu kỳ 2 ms chứ không chỉ các lần host hỏi.
* Bộ giả lập (`ecat_bus_sim.c`) có một bảng object nhỏ (giá trị mặc định
  lấy từ `od_full.csv` của drive thật) và một mô hình servo "đồ chơi": độ
  bám phụ thuộc gain, quán tính đặt sai làm giảm băng thông, gain quá cao
  thì mô-men và vị trí gợn (giả lập rung). Mô hình chỉ để thử logic lệnh,
  không dự đoán kết quả trên máy thật.

## Lớp 1: lệnh SDO

```
ETHERCAT_SDO_READ  STEPPER=stepper_x INDEX=2200 [SUB=0]
ETHERCAT_SDO_WRITE STEPPER=stepper_x INDEX=2200 [SUB=0] VALUE=3 [SIZE=n] [FORCE=1]
ETHERCAT_SDO_SAVE  STEPPER=stepper_x
```

* Dùng `STEPPER=<tên>` hoặc `SLAVE=<n>` (1 = slave đầu tiên).
* `INDEX` và `SUB` luôn là số hex (`2200`, `0x2200`, `2200h` như nhau).
  `VALUE` là số thập phân, hoặc hex nếu có `0x`.
* `WRITE` chờ hết hàng đợi chuyển động, đọc giá trị cũ, ghi, đọc lại và in
  cả ba. Kích thước lấy theo lần đọc (ghi đè bằng `SIZE=`).
* Bị chặn hoàn toàn: `6040h`, `6060h`, `607Ah`, `60C2h`, `1C12h/1C13h`,
  `1C32h/1C33h`, mọi object PDO mapping `16xxh/17xxh/1Axxh/1Bxxh`
  (master đang dùng), `1010h` (dùng `ETHERCAT_SDO_SAVE`).
* Cần `FORCE=1`: bánh răng điện tử (`6091h`, `3001h:05/06`), `607Eh`,
  `608Fh`, chiều quay `3000h:01`, khôi phục mặc định `1011h`.
* Giá trị ghi bằng SDO chỉ nằm trong RAM của drive. `ETHERCAT_SDO_SAVE` ghi
  `0x65766173` ("save") vào `1010h:01` để lưu vĩnh viễn; lệnh yêu cầu servo
  đang tắt (`M84`) cho an toàn.
* SDO vẫn dùng được khi Klipper đang shutdown do lỗi servo (đọc thông tin
  chẩn đoán), miễn là bus đã lên OP.

### Ví dụ: đặt 2200h = 3 (chịu được nhiều khung trễ hơn)

Theo bảng object đọc từ drive, `2200h:00` đang là `1`. Tham số này chỉ có
hiệu lực sau khi lưu và tắt/bật nguồn drive:

```
ETHERCAT_SDO_READ  STEPPER=stepper_x INDEX=2200
ETHERCAT_SDO_WRITE STEPPER=stepper_x INDEX=2200 VALUE=3
M84
ETHERCAT_SDO_SAVE  STEPPER=stepper_x
```

Rồi tắt/bật nguồn drive và `FIRMWARE_RESTART`. Muốn trả lại: ghi `VALUE=1`
cùng cách.

## Giám sát khung trễ phía drive

Mục tiêu: biết drive có lỡ khung nào không (tiền thân của lỗi 83.03) để
canh tải hệ thống, không chỉ dựa vào độ trễ đo ở master.

* **Phía master** (viết ở luồng in thử): luồng realtime đo thời điểm gửi
  khung so với hạn trước SYNC0, đếm khung gửi muộn hơn 50% / 75% chu kỳ, số
  khung trễ hạn và chuỗi trễ liên tiếp dài nhất (`ecat_master_timing_query`).
  Hiện ở dòng `frame timing` của `ETHERCAT_STATUS`, các cột CSV
  `late_frames`, `late_run_max`, `max_send_us`, `send_over_3q`, và cảnh báo
  trên console khi có khung trễ (`late_frame_warning: True` trong
  `[ethercat]`).
* **Bộ đếm của drive** `1C32h:0B` (SM-Event Missed: số lần dữ liệu đầu ra
  không cập nhật kịp vì lỡ sự kiện SM) và `1C32h:0C` (Cycle Time Too Small:
  drive chưa xử lý xong trước sự kiện kế tiếp). Klipper đọc bằng SDO mỗi
  `drive_counter_interval` giây (**mặc định 0 = tắt**, xem cảnh báo dưới;
  đọc một lần bằng `ETHERCAT_STATUS DRIVE=1`) trong `[ethercat]`,
  hiện ở `ETHERCAT_STATUS`, trong `printer.ethercat.drive_counters`, thành
  cột trong file CSV và phần tóm tắt cuối mỗi file log (mức tăng trong lúc
  in). Khi giá trị tăng, klippy.log có dòng cảnh báo.
* `ETHERCAT_DIAG_HISTORY STEPPER=stepper_x [COUNT=10]`: đọc lịch sử chẩn
  đoán `10F3h` (20 ô, sub 06h–19h, mỗi ô 30 byte theo ETG.1020: mã, loại
  info/warning/error, TextID, thời điểm, tham số), từ mới tới cũ. Chỉ đọc,
  không xác nhận (acknowledge) tin nào.
* `ETHERCAT_ESC_COUNTERS STEPPER=stepper_x`: đọc thanh ghi bộ đếm lỗi của
  chip EtherCAT trong drive: khung hỏng / lỗi RX / lỗi RX chuyển tiếp / mất
  link theo từng cổng (`0300h`–`0313h`), và bộ đếm watchdog dữ liệu
  quá trình `0442h`. Bộ đếm này tăng khi cáp, đầu nối hoặc nhiễu có vấn đề,
  khác với trễ do CPU.
* `ETHERCAT_SDO_READ`, `ETHERCAT_DIAG_HISTORY`, `ETHERCAT_ESC_COUNTERS` vẫn
  chạy khi Klipper đã shutdown (ví dụ ngay sau lỗi 83.03), miễn là bus đã
  lên OP trước đó.
* Khi Klipper dừng hẳn, dùng `ecat_sdo --diag` (scripts/ethercat) để đọc
  cùng các thông tin này.

**Bộ đếm drive chỉ đọc khi cần.** `drive_counter_interval` mặc định 0:
không đọc định kỳ. Khi cần debug, đọc một lần bằng `ETHERCAT_STATUS DRIVE=1`,
`ETHERCAT_ESC_COUNTERS`, `ETHERCAT_DIAG_HISTORY` hoặc `ETHERCAT_SDO_READ`.

**Sự cố 83.03 (12/12/2026) và cách sửa:** sau khi cài PR 2 lên board,
servo X thật báo 83.03 thường xuyên (cả khi đứng yên) trong khi phía master
thấy `max_send` 7–8 ms trùng đúng các lần đọc `1C32h` mỗi 5 s. Nguyên nhân:
`ecx_SDOread` gọi từ luồng `ecat-mgmt` giữ khoá/socket chung của SOEM và
chặn `ecx_send/receive_processdata` của luồng realtime khoảng 8 ms. Bản
sửa: toàn bộ mailbox, thanh ghi ESC và `ecx_readstate` chuyển vào luồng
realtime như mô tả ở mục "Cách hoạt động bên trong"; kiểm tra trạng thái
slave giờ là một BRD thanh ghi AL status mỗi giây, chỉ khi bất thường mới
đọc từng slave. Không còn luồng nào khác gửi khung khi bus ở OP.

Chưa xác minh trên drive thật:

* Omron 1S có tăng `1C32h:0B` ở chế độ DC (SYNC0) hay chỉ ở chế độ SM.
  Manual chỉ mô tả "số lần dữ liệu không cập nhật được vì lỡ sự kiện SM".
  Cách thử: so với bộ đếm khung trễ phía master sau một lần in.
* Bộ đếm có bị xoá khi bus chuyển trạng thái (`FIRMWARE_RESTART` đi qua
  INIT → PRE-OP → SAFE-OP) không. Theo ETG.1020 thường bị xoá ở PRE-OP →
  SAFE-OP, nên giá trị chỉ tính từ lần khởi động bus gần nhất.
* Nội dung thực tế của `10F3h` trên 1S (bảng OD lúc dump có `10F3h:02 = 09`,
  `:04 = 1`, tức đã có tin; mã/TextID cụ thể cần đối chiếu manual).

## Lớp 2: ETHERCAT_TUNE

```
G28
ETHERCAT_TUNE AXIS=X [STEPPER=stepper_x] [DISTANCE=20] [SPEED=50]
              [ACCEL=3000] [CYCLES=2] [INERTIA=1] [MIN_KV=] [MAX_KV=150]
              [MARGIN=1] [OSC_TORQUE=2.0] [OSC_FERR=0.005]
              [SETTLE=0.3] [STILL=0.5] [APPLY=1]
```

Quy trình:

1. Kiểm tra trục đã home, bật servo, đọc gain hiện tại của drive.
   Đoạn chạy thử: từ vị trí hiện tại đi `DISTANCE` mm về phía còn chỗ (trong
   `position_min/max`). Gia tốc máy tạm đặt bằng `ACCEL`, trả lại sau.
2. **Ước lượng quán tính** (`INERTIA=1`): đặt `3B80h:06 = 2` (ước lượng
   ngay) và `3B80h:01 = 1` (cập nhật tỉ số quán tính), chạy qua lại tới khi
   `3001h:81` (tỉ số quán tính đang dùng) ổn định (tối đa 10 vòng), ghi kết
   quả vào `3001h:01`, trả `3B80h` về như cũ. Drive cần ≥ 100 r/min và
   ≥ 2000 r/min/s để ước lượng; lệnh cảnh báo nếu `SPEED/ACCEL` thấp hơn.
   Với vít me 10 mm: 50 mm/s = 300 r/min, 3000 mm/s² = 18000 r/min/s.
3. **Đo với gain hiện tại** làm mốc. Nếu đứng yên mà đã rung thì báo.
4. **Quét gain**: Kv (gain vòng vận tốc) đi qua các nấc 8, 10, 12, 15, 18,
   22, 27, 33, 39, 47, 56, 68, 82, 100, 120, 150, 180 Hz (từ một nửa Kv hiện
   tại hoặc `MIN_KV`, tới `MAX_KV`). Kp, Ki và bộ lọc mô-men được nhân theo
   cùng tỉ lệ để giữ nguyên tỉ số hiện có của drive (giới hạn Kp ≤ Kv/2,
   lọc mô-men ≥ 4·Kv). Ghi cả bộ gain 1 và 2 (`3213/3214h`, `3223/3224h`,
   `3233/3234h`). Ở mỗi nấc: chạy qua lại `CYCLES` lần, lấy RMS/đỉnh sai
   lệch bám khi chạy; chờ `SETTLE` s rồi đo `STILL` s lúc đứng yên.
5. **Phát hiện rung** lúc đứng yên: độ lệch chuẩn mô-men > `OSC_TORQUE` (%)
   hoặc dao động sai lệch bám (max - min) > `OSC_FERR` (mm). Ngưỡng được
   nới tối đa 50% nếu máy đã hơi ồn với gain ban đầu.
6. Dừng ở nấc rung đầu tiên, chọn nấc thấp hơn `MARGIN` nấc. Nếu tới
   `MAX_KV` mà không rung thì lấy nấc cao nhất.
7. `APPLY=1`: ghi gain đề xuất vào drive (chưa lưu). `APPLY=0` hoặc khi lỗi:
   trả lại gain ban đầu (và tỉ số quán tính ban đầu nếu lỗi giữa chừng).
8. Báo cáo CSV `ecat_tune_<stepper>_<thời gian>.csv` trong `log_dir`
   (mặc định `~/printer_data/logs`): mỗi nấc một dòng với gain, sai lệch bám
   RMS/đỉnh khi chạy, mô-men, dao động lúc đứng yên, lý do dừng.

Kết quả chỉ nằm trong RAM của drive. In thử; nếu tốt thì `M84` rồi
`ETHERCAT_SDO_SAVE STEPPER=stepper_x`. Nếu không tốt, tắt/bật nguồn drive
hoặc chạy lại với `APPLY=0`.

Ví dụ trong mô phỏng (slave 1, quán tính thật giả lập 300%):

```
Inertia ratio: 0% -> 300%
Kv= 47.0Hz Kp=  9.8Hz: following error rms 0.4631mm ..., standstill torque ripple 0.00%
Kv= 56.0Hz Kp= 11.7Hz: following error rms 0.3852mm ..., standstill torque ripple 0.00%
Kv= 68.0Hz Kp= 14.2Hz: following error rms 0.3136mm ..., standstill torque ripple 6.50% -> VIBRATION
Recommended (1 level(s) below the first vibration): Kp=9.8Hz Kv=47.0Hz Ki=11.5Hz Tf=329.0Hz, inertia ratio 300%
```

## Màn hình LCD (KlipperScreen): EtherCAT Tuning

Panel `scripts/ethercat/klipperscreen/ethercat_tune.py` thêm nút
**EtherCAT Tuning** vào menu **More** của KlipperScreen trên Fly C5:

* Chọn trục X / Y / Z (servo `stepper_x/y/z`).
* Ô nhập số (chạm để gõ bằng bàn phím số, hoặc nút -/+): quãng chạy, tốc độ, gia tốc, Kv tối đa; công tắc "Ước lượng
  quán tính" (`INERTIA`) và "Áp dụng kết quả" (`APPLY`).
* Hàng nút trên cùng (nền xanh đậm): **Home** (`G28`), **Tune X** (bấm 2 lần trong 5 s mới chạy, trục phải
  đã home), **Trạng thái** (`ETHERCAT_STATUS`), **Lưu vào drive** (bấm 2 lần:
  `M84` rồi `ETHERCAT_SDO_SAVE`).
* Ô log bên dưới hiện từng nấc gain và kết quả đề xuất. Trong lúc tune các
  nút khác bị khoá; nút dừng khẩn cấp của KlipperScreen vẫn dùng được.

Cài (trên board, sau khi đã cập nhật klipper_mcu và klippy theo PR này):

```
python3 scripts/ethercat/klipperscreen/install.py      # tự tìm ~/KlipperScreen
sudo systemctl restart KlipperScreen
```

Script chép panel vào `KlipperScreen/panels/`, thêm dòng vào
`.git/info/exclude` để cập nhật KlipperScreen không báo lỗi, và thêm mục
menu vào `printer_data/config/KlipperScreen.conf` (giữa hai dòng đánh dấu
`#~# ethercat_tune`). Gỡ: `install.py --revert`. Có thể chỉ định
`--ks <thư mục KlipperScreen> --conf <KlipperScreen.conf>` nếu FlyOS đặt
khác chỗ.

## Bảng object Omron 1S được dùng

| Object | Tên (manual I586) | Giá trị trên drive (`od_full.csv`) | Kiểm chứng |
|---|---|---|---|
| `1010h:01` | Store Parameters | 1 | Chuẩn CiA 301; manual (mục 3002h) nói lưu bằng 1010h:01 |
| `2200h:00` | Communications Error Setting | 1 | Đã bàn ở luồng Orca; cần lưu + tắt/bật nguồn |
| `3001h:01` | Inertia Ratio (%) | 0 | Manual 9-2-2 |
| `3001h:81` | Inertia Ratio Display | 0 | Manual: tự cập nhật khi `3B80h:01 = 1` |
| `3213h:01`, `3214h:01` | 1st/2nd Position Control Gain, Proportional Gain (0,1 Hz) | 66 | Manual 9-4-4 (mặc định 44, dải 0–5000) |
| `3223h:01/02`, `3224h` | 1st/2nd Velocity Control Gain, Proportional/Integral Gain | 316 / 77 | Tên theo manual 9-4-9; đơn vị 0,1 Hz **chưa xác minh** |
| `3233h:02`, `3234h` | 1st/2nd Torque Command Filter, Cutoff Frequency | 2212 | Tên theo manual 9-4-14; đơn vị 0,1 Hz **chưa xác minh** |
| `3B80h:01..06` | Load Characteristic Estimation | 0,0,0,0,100,1 | Manual 9-7-15 (mặc định `:01 = 1`, drive này đang 0) |
| `3112h:01` | ODF Velocity Feed-forward, gain | 300 | Dùng cho lớp 3 |

Easy Tuning của Sysmac Studio cũng chỉnh đúng nhóm object này (`3011h:04`,
`3120h:11`, `3213/3214h:01`, `3223/3224h:01/02`, `3233/3234h:02`), nên
cách quét gain ở trên không đụng vào object lạ.

## Trước khi chạy trên máy thật

1. **Gắn cơ khí thật** (vít me, bàn trượt, tải). Tuning trên motor quay tự
   do cho kết quả sai: quán tính gần 0, gain lên rất cao rồi rung khi lắp
   tải.
2. Đọc lại các object ở bảng trên bằng `ETHERCAT_SDO_READ`, so với
   `od_full.csv`. Xác minh đơn vị của `3223h` và `3233h` trong manual I586
   (mục 9-4) và chỉnh `GAIN_LIMITS` trong `ethercat_tune.py` nếu cần.
3. Ghi lại gain gốc (CSV có sẵn dòng `start`). Có thể chụp toàn bộ
   object bằng công cụ dump OD như lần trước.
4. Mã nguồn đang chạy trên board (`/root/klipper-ecat`) có thể khác nhánh
   này. Khi triển khai: so sánh với nhánh, build lại klipper_mcu (có lệnh
   `ecat_sdo_*`, `ecat_servo_stats` mới) và chép
   `klippy/extras/ethercat_tune.py` (đã có trong `install_host.py`).
5. Chạy lần đầu với biên độ nhỏ: `ETHERCAT_TUNE AXIS=X DISTANCE=10
   SPEED=30 ACCEL=1000 MAX_KV=40`, tay để gần nút dừng khẩn cấp.
6. `ETHERCAT_SDO_SAVE` lưu **toàn bộ** tham số trong RAM của drive, kể cả
   những gì đã ghi bằng SDO trước đó.

Rủi ro đã biết:

* Ngưỡng rung (`OSC_TORQUE`, `OSC_FERR`) là đoán, phải chỉnh theo máy thật.
  Rung tần số cao hơn 250 Hz (một nửa tần số chu kỳ 2 ms) có thể không thấy
  rõ qua 6077h; khi đó dùng thêm chức năng phát hiện rung/FFT của drive.
* SDO chạy cạnh PDO thêm vài khung Ethernet mỗi lần; ở chu kỳ 2 ms không
  đáng kể, nhưng vẫn nên xem `latency max` và `lost_frames` sau khi tune.
* `ETHERCAT_SDO_SAVE` yêu cầu servo tắt. Chưa rõ Omron có cho lưu khi đang
  OP hay không (CiA 301 cho phép); nếu drive từ chối sẽ thấy mã abort.

## Lớp 3 (sau này): feedforward

* Bước nhỏ: quét `3112h:01` (ODF velocity feed-forward gain) bằng SDO để
  giảm sai lệch bám khi chạy đều, cùng cách đo như `ETHERCAT_TUNE`.
* Bước lớn: gửi vận tốc/mô-men đặt trước từ Klipper qua PDO. Các PDO cố
  định 1702h–1705h của drive không có `60B1h` (velocity offset); 1705h có
  `60B2h` (torque offset) nhưng đi kèm cả `60FFh/6060h/60E0h/60E1h`. Hướng
  hợp lý: sửa PDO có thể cấu hình `1600h` thành `6040h + 607Ah + 60B1h
  (+60B2h)` ở PRE-OP, rồi luồng realtime tính vận tốc từ chuỗi bước ảo
  (chênh lệch vị trí đặt giữa hai chu kỳ). Cần kiểm tra trong manual xem
  `60B1h/60B2h` có map được vào `1600h` không.
