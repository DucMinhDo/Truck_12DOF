# Truck_12DOF — mô phỏng đầu kéo và sơ mi rơ moóc

## Chạy lần đầu

1. Mở thư mục `Truck_12DOF` trong MATLAB R2025a có Simulink. Lưu các biến cần giữ trước khi chạy vì mỗi script trong `runs/` gọi `clearvars`.
2. Đóng mô hình đang mở sau khi lưu thay đổi của bạn. Mở [main.m](main.m), giữ `task = 3` và nhấn **F5**.
3. Mặc định xe chạy ca D vào cua trên đường khô bằng quỹ đạo B có sẵn. Xem sáu hình và bảng `metrics`. Dữ liệu nằm trong `results/closed_loop/scenario_12/road_1/case_D.mat` và CSV cùng tên.

Lần chạy này chỉ cần MATLAB và Simulink. Script cấu hình bản mô hình trong bộ nhớ rồi đóng mà không lưu SLX. Chạy trực tiếp nút Run của SLX có thể cho cấu hình khác.

**Muốn đổi ca**, sửa phần đầu file tương ứng trong `runs/` rồi nhấn F5 ngay tại đó. Các số 01–06 là lựa chọn độc lập. Không cần chạy tuần tự.

| task | Script | Công việc | Điều kiện |
|---|---|---|---|
| 1 | [run_01_planning](runs/run_01_planning.m) | Chỉ tối ưu và lưu quỹ đạo | CasADi và IPOPT |
| 2 | [run_02_open_loop](runs/run_02_open_loop.m) | So sánh vòng hở với TruckSim hoặc vẽ lại S1 | TruckSim khi mô phỏng mới |
| 3 | [run_03_closed_loop](runs/run_03_closed_loop.m) | Chạy một hoặc nhiều ca vòng kín | DLC tự tạo tham chiếu, vào cua cần MAT |
| 4 | [run_04_comparison](runs/run_04_comparison.m) | Đọc kết quả, vẽ, xuất bảng và hình | MAT từ 03 hoặc 05 |
| 5 | [run_05_robustness](runs/run_05_robustness.m) | Kiểm tra sai lệch độ bám, tải, nhiễu | Quỹ đạo B đường khô |
| 6 | [run_06_paper](runs/run_06_paper.m) | Chọn nhóm S1–S5 cho bài báo | Tùy nhóm và thao tác |

Từ Command Window tại thư mục gốc, có thể chạy trực tiếp như sau.

```matlab
setup_paths
testProjectLayout     % Kiểm tra đường dẫn và luật bám, không chạy Simulink
run_03_closed_loop    % Đọc thông số trong file 03
```

## 03 và 04 • Chạy từng ca rồi so sánh

Ví dụ trong file 03, thay các dòng tương ứng rồi chạy một lần để thu ba ca.

```matlab
cfg.scenario = 12;
cfg.road = 1;
cfg.speed = 1;
cfg.reverse = false;
cfg.cases = ["B","C","D"];
cfg.test = "nominal";
cfg.plot = false;
cfg.save = true;
```

Mở file 04, chọn cùng kịch bản, mặt đường, tốc độ, hướng cua và danh sách ca. Nhấn F5. Đặt `cfg.export = true` và `cfg.format = "pdf"` hoặc `"png"` để xuất hình và CSV vào `results/comparison/`.

- Sau khi chỉnh bộ điều khiển D, chỉ cần chạy 03 với `cfg.cases = "D"`, rồi chạy lại 04 với ba ca. Nếu mới có D, chọn `"D"` trong 04.
- Mỗi MAT của 03 và 05 chứa `runData`, `metrics`, `cfg` và `caseId`. Workspace giữ lần cuối. Mỗi lần chạy lại **ghi đè ca cùng tên**. Sao chép kết quả cần giữ trước khi thay đổi tham số.
- Hàm vẽ kiểm tra thời gian, quỹ đạo, độ bám và ngưỡng lực. A và B thường có quỹ đạo khác nhau. Dùng S2 để so sánh hai quỹ đạo tối ưu.
- Chế độ D bật luật chống lắc. Nếu tín hiệu chưa vượt ngưỡng kích hoạt, mô-men có thể bằng 0. Kiểm tra bằng `max(abs(runData.u.rollMoment))`.

| `cfg.scenario` | Tham chiếu | Lựa chọn |
|---|---|---|
| 11 | Chuyển làn kép (DLC), tạo trong bộ nhớ | B/C/D, `cfg.speed` từ 1 đến 4 ứng với 13, 14.5, 16, 17.5 m/s trước giới hạn độ bám |
| 12 | Cua động lực học | A/B/C/D, `cfg.reverse = true` cần quỹ đạo đảo chiều đã tạo ở 01 |
| 13 | Cua động học | B/C/D, chạy 01 với `options.type = "kinematic"` trước |

`cfg.road` nhận 1 khô, 2 ướt, 3 tuyết, 4 băng. File 03 dùng cùng độ bám cho xe và bộ điều khiển. Đổi mặt đường ở 03 không chạy lại tối ưu.

| caseId | Quỹ đạo | Bù nhiễu | Chống lắc chủ động |
|---|---|---|---|
| A | A | Có | Tắt |
| B | B | Có | Tắt |
| C | B | Tắt, ESO vẫn hoạt động | Tắt |
| D | B | Có | Bật |

## 01 • Tạo quỹ đạo

Nếu MATLAB chưa thấy CasADi, đặt biến môi trường trỏ đến thư mục chứa `+casadi` trong phiên MATLAB hiện tại. Thay đường dẫn ví dụ bằng vị trí thực tế.

```matlab
setenv('CASADI_MATLAB_PATH','D:/Apps/Casadi')
setup_paths
setupCasadi
```

Trong 01, chọn `options.type = "dynamic"`, `options.caseId = "B"`, `options.hyMax = 3000` (N), `options.N = 300`, `options.road = 1`. Đặt `options.reverse = true` cho cua đảo chiều. Chọn A để bỏ ràng buộc Hy. Ca C và D dùng quỹ đạo B. Chế độ `"kinematic"` dùng cấu hình riêng cho cua đơn.

Khi `options.save = true`, kết quả được lưu vào `data/references/`.

| Quỹ đạo | Tên file |
|---|---|
| Động lực học A | `Hy12DOF_unbounded_results.mat` |
| Động lực học B, C, D | `Hy12DOF_Casadi_results.mat` (có sẵn) |
| Đảo chiều | Thêm tiền tố `reverse_` vào tên động lực học |
| Động học | `Circular12DOF_results.mat` |

Nghiệm động lực học bị loại giữ nguyên file cũ. Xem `result.feasible` và `results/planning/Hy12DOF_Casadi_debug.mat`. Tên file không chứa N, giới hạn lực hay mặt đường. Sao lưu trước khi quét tham số. Cua thường ở 03 ưu tiên file trên, sau đó tìm `plan0_300_0.mat` hoặc `plan3_300_0.mat` trong `results/paper/`.

## 02 • Vòng hở

Mở TruckSim 2016.1 với giấy phép Solver for Windows còn hiệu lực. Cần đúng bộ dữ liệu Run được chỉ trong `tests/test_open_loop/openloop.par`. Nếu cài ở vị trí riêng, đặt `TRUCKSIM_DATADIR` trỏ tới thư mục chứa `Runs` và `TRUCKSIM_PROGDIR` tới thư mục chứa `Programs`.

- Chọn `cfg.road` khớp TruckSim và `cfg.stopTime` theo giây. Script dùng `openLoopParameters.m` riêng và sao chép cấu hình sang `build/trucksim/`. Nếu dừng ở giây 0, xem `build/trucksim/openloop_log.txt`.
- Lần đầu để `cfg.simulate = true`, `cfg.save = true`. Để vẽ lại, đặt `cfg.simulate = false`, `cfg.plot = true`. Tín hiệu đã căn trễ nằm trong `results/open_loop/road_1.mat` cho đường khô. Bảng RMS và chênh lệch đỉnh được xuất khi bật cả vẽ và lưu. Bộ kênh TruckSim này không có lực mâm kéo.

## 05 • Độ bền vững

Chọn `cfg.tests = "wet"` hoặc `["wet","payload","noise"]` và `cfg.cases = "B"`, `"C"` hoặc `["B","C"]`. Dùng quỹ đạo B đường khô. Ca wet có độ bám xe 0.60 và bộ điều khiển 0.85. Kết quả ở `results/robustness/<tên phép thử>/case_B.mat` và tương tự cho C.

Để vẽ lại, chọn 04 với `cfg.scenario = 12`, `cfg.reverse = false`, `cfg.test = "wet"` (hoặc `"payload"`, `"noise"`) và các ca đã lưu. Thư mục được chọn theo tên phép thử.

## 06 • Tái lập bài báo

Chạy trong phiên MATLAB mới. S1 dùng dữ liệu vòng hở, S2 dùng các nghiệm tối ưu, S3–S5 có bộ kết quả riêng trong `results/paper/`. Muốn dùng các MAT của 03 và 05, chọn 04.

```matlab
paper.groups = ["S3","S4"];
paper.replan = false;
paper.resimulate = true;
paper.plot = true;
paper.export = false;
paper.tests = ["nominal","wet"];
```

| Nhóm | Phép thử |
|---|---|
| S1 | Vòng hở đường khô với TruckSim |
| S2 | So sánh quỹ đạo A/B. Bật `replan` để tạo bộ chín nghiệm |
| S3 | `nominal` chạy B/C/D |
| S4 | `wet`, `payload`, `noise` chạy B/C |
| S5 | `dlc1` đến `dlc4` và `reverse` chạy B/D |

Để `paper.tests = strings(1,0)` để chạy đủ nhóm. Chỉ tạo quỹ đạo bằng cách bật riêng `replan`. Chỉ vẽ lại bằng cách tắt `replan` và `resimulate`. Bật `export` để lưu PDF và CSV trong `results/paper/figures/`. Với S3–S5, ưu tiên nghiệm trong `results/paper/`, sau đó dùng tham chiếu danh định phù hợp trong `data/references/`.

### Quy trình batch và hình Python

Từ PowerShell tại thư mục gốc, chạy các lệnh sau để tái lập bộ dữ liệu đầy đủ sử dụng CasADi, sau đó vẽ bằng Python có NumPy và Matplotlib. Bộ batch này không chạy S1.

```powershell
matlab -batch "setup_paths; paperPlans"
matlab -batch "setup_paths; paperTracking"
matlab -batch "setup_paths; paperExport; paperChecks"
python paper/paperFigures.py results/paper/python_figures
```

`paperPlans([3 300 1])` tạo riêng cua đảo chiều với giới hạn 3 kN và 300 khoảng. Để chọn một phần mô phỏng, dùng `setup_paths; paperTests = ["unbounded","nominal","dlc4"]; paperTracking`. Ca `unbounded` dùng A. Có thể đặt `paperOutputDir` khi gọi trực tiếp `paperTracking`.

## Cách đọc kết quả

- Tệp plan*.mat lưu nghiệm, đường và tham chiếu. Tệp plan*.csv chứa thống kê, sai số ràng buộc và khuyết tật lớn nhất của phương trình động lực học sau chuẩn hóa. Peak1, Peak2 (kN) và End1, End2 (m) dùng hai bước RK4, tối đa 1 ms và 0,5 ms. End đo sai lệch vị trí khối tâm đầu kéo tại cuối quỹ đạo.
- Tệp <kịch bản>_<ca>.mat lưu runData và metrics. Tệp tracking_summary.csv tổng hợp các chỉ số tính ở chu kỳ 0,5 ms. Các tệp *_series.csv của mô phỏng bám lấy mỗi mẫu thứ mười để vẽ và giữ mẫu cuối.
- Với chuyển làn, Margin_kN và Exceedance_s chỉ đối chiếu với 3 kN. Không áp đặt giới hạn lực trong bài thử này. Speed_mps là tốc độ mục tiêu sau tăng tốc cho chuyển làn và tốc độ tham chiếu lớn nhất cho bài vào cua.
- Trong ca tăng tải, phần khối lượng tăng thêm thuộc khối lượng được treo. Chỉ mô hình xe dùng thông số tải mới. Trong ca nhiễu, bốn kênh tốc độ góc nhận nhiễu chuẩn độc lập 0,10 độ/s và độ lệch +0,05 độ/s, seed 1729. Dữ liệu trạng thái dùng để đánh giá lấy trước điểm chèn nhiễu.
- Cua đảo chiều gồm hai cung 60 độ bán kính danh định, nối bởi 10 m đường thẳng. Hình học dùng cùng hàm reversePose cho cả tối ưu và đánh giá. Điều kiện chiếu cục bộ của cầu sơ mi rơ moóc là sai số tiếp tuyến bằng 0 trong khoảng ±3 m quanh q-D.
- Các thời gian giải chỉ mô tả từng lần chạy. Nghiệm 3 kN danh định dùng vòng lặp gốc. Các nghiệm khác dùng cùng ràng buộc xếp theo nhóm trong CasADi để giảm số lần gọi MEX. Thứ tự ràng buộc, tải máy và phiên bản thư viện có thể làm thay đổi số vòng lặp và nghiệm cục bộ.


## Tìm code theo chức năng

| Thư mục | Nội dung |
|---|---|
| `runs/`, `simulation/` | Lựa chọn công đoạn và mã điều phối Simulink |
| `config/` | Thông số xe, điều khiển, ca A–D, cấu hình DLC |
| `models/` | Mô hình chính `Truck12DOF_Sim_DLC_Hitch.slx`, mô hình khác và thư viện |
| `src/` | Động lực học, điều khiển, ESO, cơ cấu chấp hành, tham chiếu, hàm dùng chung |
| `planner/` | CasADi, bộ giải và xuất tham chiếu |
| `analysis/`, `plots/` | Tính chỉ số, đọc và vẽ lại kết quả |
| `tests/`, `paper/` | Kiểm thử, TruckSim và các thí nghiệm bài báo |
| `build/`, `results/` | Cache, mã sinh, bản chạy TruckSim và kết quả cục bộ, Git bỏ qua |

Dùng `setup_paths` thay cho việc thêm đệ quy cả cây thư mục. Nếu đã lưu đường dẫn cũ trong MATLAB, kiểm tra `which sim_para -all` và `which openLoopParameters -all`. Các script chạy mô phỏng đặt cache và codegen của phiên Simulink vào `build/`.

### Tín hiệu từ các khối To Workspace

Mỗi khối lưu một `timeseries` theo `Ctrl.Ts`. Mô hình trả về các biến
trong `out`. Nếu mô hình cũ đang mở, lưu riêng các thay đổi cần giữ và
mở lại bản SLX từ đĩa trước lần chạy mới.

| Biến | Khối và vị trí | Số kênh |
|---|---|---:|
| `out.truckState` | `State_Log` trong `Vehicle Dynamic Model` | 18 |
| `out.truckLTR` | `LTR_Log` trong `Vehicle Dynamic Model` | 3 |
| `out.truckHy` | `Hitch_Log` trong `Vehicle Dynamic Model/Vehicle Body Dynamic/Fifth wheel`, cùng tín hiệu với cổng Hy | 1 |
| `out.truckESO` | `Subsystem/ESO_Log`, trước Selector | 15 |
| `out.u` | `Applied_Commands` ghi góc lái, mô-men kéo, mô-men chống lắc và 6 mô-men phanh gửi vào xe | 9 |
| `out.Fx` | `Longitudinal_Forces` ghi lực dọc yêu cầu và lực dọc sau giới hạn | 2 |
| `out.T_target` | `Torque_Targets` ghi mô-men kéo và 6 mô-men phanh mục tiêu trước bộ lọc | 7 |
| `out.mode` | `Drive_Mode` ghi chế độ kéo (+1), đi trớn (0) hoặc phanh (−1) | 1 |

Hàm `truckSamples` dùng chiều thời gian của `timeseries` để đưa mỗi mẫu
về một hàng. Ví dụ, `[t,X] = truckSamples(out.truckState,18);`.
Bốn khối cuối nằm trong `Subsystem/Torque Allocation`. Sau khi đổi mô hình,
chạy lại `main` để có đủ bốn biến. `trackingRun` lấy thời gian từ `out.u.Time`
và kiểm tra các mốc của ba tín hiệu còn lại trước khi tạo bảng `runData.u`.
Các cột phanh theo thứ tự trái, phải của cầu trước, cầu sau và sơ mi rơ moóc.
Góc lái tính bằng rad, lực bằng N và mô-men bằng N·m.

Bảng chỉ số dùng thời gian ghi thực tế. Sai số góc tính theo
độ, độ lệch hai cầu chiếu lên pháp tuyến quỹ đạo tham chiếu từng cầu.
`Margin_kN` âm khi vượt ngưỡng, `Exceedance_s` dùng đầu trái mỗi khoảng.

## Phân bổ lực và mô-men

Nếu đang mở mô hình cũ, hãy lưu riêng các thay đổi đang làm và mở lại
`Truck12DOF_Sim_DLC_Hitch.slx` từ đĩa trước khi chạy `main`.
Trong `control_para.m`, giữ cùng cấu hình cho các ca A–D của bài báo.

- `Ctrl.Ts = 0.0005` s dùng chung cho cả nhánh kéo và phanh.
- `Alloc.enableBaseBrake = true` chia lực phanh cơ sở theo cầu trước,
  cầu sau đầu kéo và sơ mi rơ moóc với tỷ lệ 35/40/25%. Mỗi cầu chia đều
  giữa hai bên theo giới hạn bám của bên yếu hơn. Sau khi cộng hiệu chỉnh
  tốc độ bánh, mô-men mục tiêu được giới hạn từng nhóm. Đặt `false` để
  thử riêng ảnh hưởng của phanh cơ sở. Lọc và khóa liên động vẫn hoạt động.
- `Drive.smoothMode = 1` dùng bộ lọc bậc nhất như trong bài báo.
  Giá trị `2` dùng hai tầng thích nghi cho nhánh kéo để thử đối chứng.
- Khối `Grip_and_Interlock` giới hạn lại mô-men sau lọc theo độ bám
  hiện tại. Khi độ bám giảm đột ngột, tốc độ nhả có thể vượt mức danh định.
  Khi mô-men kéo vượt 300 N·m, phanh trước không được tăng thêm.

Sau `plot_scenario` hoặc `capture_scenario`, có thể kiểm tra riêng lệnh mô-men.

```matlab
d = allocationDiagnostics(runData.u,Alloc,0.1);
nnz(d.torqueViolation)
nnz(d.interlockViolation)
plot(d.time,[d.FxRequested d.FxLimited d.FxDisplay])
xlabel('Time (s)')
ylabel('Force (N)')
legend('Requested','Limited','Torque equivalent (filtered)')
```

Hai bộ đếm kiểm tra giới hạn định mức của cơ cấu chấp hành và khóa liên động.
Khả năng bám từng bánh chỉ dùng nội bộ nên không kiểm tra được giới hạn
bám tức thời từ bốn tín hiệu này. Tham số cuối là hằng số thời gian tính bằng
giây, chỉ áp dụng cho `FxDisplay`. Bỏ tham số này để xem trực tiếp
`FxEquivalent`. Đây là lực quy đổi từ lệnh mô-men, có thể khác lực lốp
thực tế. Hai phép kiểm tra luôn dùng dữ liệu gốc.

## Luật bám chung

`steeringReference` giữ nguyên 12 kênh gốc và thêm X, vận tốc ngang của
khối tâm đầu kéo và góc lái cấp trước. Với nghiệm động lực học mới,
`result.steeringCalibration` mô tả ánh xạ đã dùng trong planner.
Nghiệm cũ thiếu trường này được hiểu là góc bánh xe hiệu dụng.
Nếu nghiệm cũ đã dùng hiệu chỉnh, cần bổ sung đúng thông số lúc tối ưu
hoặc tạo lại nghiệm. Với nghiệm động học dùng trạng thái thứ sáu.
Khi không có góc tối ưu, lấy atan(L*kappa) và quy đổi sang lệnh lái.

`pathTrackingSMC` chiếu sai lệch vị trí khối tâm lên trục dọc và ngang
theo hướng đầu kéo tham chiếu. Đạo hàm sai số ngang bao gồm chuyển động
quay của hệ trục. Hai tín hiệu nội bộ là
`pathData = [sPath; er; ePsi; eNormal; eNormalDot]` và
`artData = [sArt; eGammaDot; eGamma]`. Các chỉ tiêu sai số cầu xe vẫn tính
theo pháp tuyến của từng đường bám trong `trackingMetrics`.
