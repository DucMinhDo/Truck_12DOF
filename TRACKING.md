# Chạy các trường hợp trong bài báo

Mở thư mục Truck_12DOF trong MATLAB. Mô hình chính là
`Truck12DOF_Sim_DLC_Hitch.slx`, lưu ở định dạng R2025a.
`main.m` nạp hoặc tạo tham chiếu rồi gọi Simulink. Bộ tối ưu chạy riêng.

## Vẽ đồ thị

Với mã 11, 12 hoặc 13, chạy hai lệnh sau trong thư mục `Truck_12DOF`.
Nếu đã chạy mô hình mới và `out` có đủ tám tín hiệu bên dưới, chỉ cần lệnh thứ hai.

```matlab
main
plot_scenario
```

Script tạo `runData` cho lần chạy vừa rồi, bảng `metrics` và cấu trúc `figs`.
Sáu hình lần lượt thể hiện bám quỹ đạo, sai số, lực mâm kéo và lắc ngang,
lệnh điều khiển, sai số quan sát ESO và phân bổ lực kéo/phanh.
Đường chấm trên đồ thị lực là ±`PlannerDefaults.hyMax` để đối chiếu
cho mọi trường hợp, kể cả khi quỹ đạo không có ràng buộc này.
Kiểm tra giá trị đó khi dùng tệp đã lập với giới hạn khác.

Để thu nhiều ca mà chưa mở hình, dùng `capture_scenario` thay cho
`plot_scenario`. Do `main` gọi `clear`, lưu dữ liệu trước khi chạy ca tiếp
theo. Ví dụ, sau ca B dùng `B = runData; save('S3_B.mat','B')`. Làm tương tự
với C và D. Sau lần chạy cuối, nạp lại từng ca bằng `load('S3_B.mat','B')`,
`load('S3_C.mat','C')` và `load('S3_D.mat','D')` trước khi so sánh.

| Kịch bản | Lệnh sau khi có dữ liệu | Kết quả |
|---|---|---|
| S1 | `plot_S1` sau `test_open_loop/run_open_loop.m` | Vẽ lại từ tín hiệu đã căn trễ, tính RMS và chênh lệch đỉnh có dấu so với TruckSim. Bộ kênh TruckSim hiện có chưa xuất lực mâm kéo. |
| S2 | `plot_S2` | Đọc các tệp quỹ đạo A, B có sẵn, gồm cả lực ở giữa khoảng. Có thể vẽ riêng một ca. |
| S3 | `[figs,metrics] = plot_S3(B,C,D);` | So sánh vào cua danh định, mã 12. |
| S4 | `plot_S4(B,C)` | So sánh hai ca có cùng sai lệch độ bám. Với dữ liệu thử tải hoặc nhiễu riêng, dùng thêm nhãn như `plot_S4(B,C,"Payload +20%")`. |
| S5a | `plot_S5(B,D)` | So sánh chuyển làn kép ở cùng một tốc độ, mã 11. |
| S5b | `plot_S5("bend",B,D)` | So sánh hai lần bám cùng quỹ đạo cua đảo chiều đã cung cấp, mã 12. |

Các lệnh vẽ không tạo nhiễu, thay tải, lập quỹ đạo hoặc chạy lại mô phỏng.
Mã 13 dùng `Circular12DOF_results.mat` do `run_circular_12DOF.m` tạo.
Mã 12 nạp nghiệm động lực học. Khi thiếu tệp ở thư mục gốc, `main.m`
tìm nghiệm tương ứng trong `paper_results`.

Khi quét tham số, lưu riêng từng nghiệm B hoặc từng lần chạy, rồi gọi
hai hàm dưới đây với các tệp và biến tương ứng.

```matlab
plot_S2(["B2.mat","B3.mat","B4.mat","B5.mat"])
plot_S5([B1 B2 B3 B4],[D1 D2 D3 D4])
```

S2 đọc giới hạn từ mỗi tệp, bỏ trống thống kê IPOPT khi tệp cũ thiếu dữ liệu.
S5 dùng vận tốc tham chiếu cuối pha tăng tốc sau giới hạn bám.
Để xuất một hình và bảng kết quả của lần vẽ vừa chọn, lấy cả hai đầu ra
`[figs,metrics]` như ví dụ S3 rồi dùng
`exportgraphics(figs.loads,'S3_loads.pdf','ContentType','vector')` và
`writetable(metrics,'S3_metrics.csv')`.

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

## Quỹ đạo vào cua động lực học

Dùng `run_Hy_12DOF.m` với `road_condition = 1` trong workspace để tạo
quỹ đạo danh định trên đường khô. Script giữ giá trị `road_condition`
nếu đã tồn tại. Đặt `planCase` trong script trước mỗi lần lập quỹ đạo.
CasADi được lấy từ MATLAB path, biến môi trường `CASADI_MATLAB_PATH`
hoặc thư mục Casadi cạnh thư mục cài MATLAB.

| planCase | Tệp xuất khi nghiệm được chấp nhận | Ràng buộc lực ngang mâm kéo |
|---|---|---|
| A | `Hy12DOF_unbounded_results.mat` | Bỏ cả hai tập bất đẳng thức và kiểm tra ngưỡng lực khi xuất |
| B | `Hy12DOF_Casadi_results.mat` | Giới hạn tại nút và giữa khoảng, mặc định 3000 N |

Cả hai trường hợp đều lưu lực tại nút và giữa khoảng. Kiểm tra
`result.feasible` sau khi lập quỹ đạo. Nếu nghiệm bị loại, tệp quỹ đạo
cũ vẫn còn trên đĩa. Khi quét nhiều giới hạn, lưu riêng từng kết quả
trước khi giải tiếp vì các lần chạy B dùng chung tên tệp.

## Điều khiển bám

Chọn `scenario_id = 12` trong `main.m` cho bài toán vào cua động lực học.
Đổi `caseId` ở đầu tệp, sau đó chạy `main.m` từ base workspace.

| caseId | Quỹ đạo | Bù nhiễu | Chống lắc chủ động |
|---|---|---|---|
| A | A | Có | Tắt |
| B | B | Có | Tắt |
| C | B | Tắt, ESO vẫn hoạt động | Tắt |
| D | B | Có | Bật |

- S4, sai lệch độ bám. Giữ quỹ đạo B đã lập với hệ số 0.85. Chọn
  `road_condition = 2`, `matchPlantFriction = false` và lần lượt chạy B, C.
  Xe dùng 0.60, bộ dự báo và phân bổ lực vẫn dùng 0.85.
- S5, chuyển làn kép. Chọn `scenario_id = 11`, `matchPlantFriction = true`
  và `speed_case` từ 1 đến 4.
- Quỹ đạo động học. Chọn `scenario_id = 13` sau khi lập quỹ đạo bằng
  `run_circular_12DOF.m`.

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

Chạy `main.m` hoặc `paperTracking.m` khi mô hình đã đóng. Hai script gọi
`configureTrackingModel` để kết nối mô hình 12-DOF và cấu hình bộ điều khiển
trong bộ nhớ. Chạy trực tiếp tệp SLX sẽ dùng cấu hình lưu sẵn của tệp.
Không cần sửa SLX. Dùng `testGeneralTracking` để kiểm tra các phép biến đổi.

```matlab
paperTests = ["unbounded","nominal","dlc4"];
paperTracking
```

`unbounded` chạy A với plan0_300_0, `nominal` chạy B/C/D với plan3_300_0.
Các thử nghiệm dùng chung bộ điều khiển. Giới hạn góc lái phụ thuộc vào
cấu hình đầu vào. Giới hạn tốc độ lái lấy từ `PlannerDefaults.steerRateMax`.
Có thể đặt `paperOutputDir` để lưu kết quả riêng. Xóa biến này bằng
`clear paperOutputDir` để quay lại `paper_results`.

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
