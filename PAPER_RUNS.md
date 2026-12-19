# Kết quả cho các mục 5.3–5.6

Chạy tại thư mục Truck_12DOF bằng MATLAB R2025a, Simulink và CasADi với IPOPT. Không chạy TruckSim. Dùng phiên MATLAB batch riêng cho mô phỏng vì script thiết lập các biến trong base workspace. Không lưu các thay đổi tạm của mô hình.

## Tái lập

1. Khai báo CASADI_MATLAB_PATH nếu CasADi chưa có trong MATLAB path hoặc tại D:/Apps/Casadi.
2. Chạy paperPlans để tạo chín quỹ đạo. Để chọn một ca, truyền một hàng gồm giới hạn kN (0 nghĩa là không giới hạn), số khoảng và cờ cua đảo chiều. Ví dụ, paperPlans([3 300 1]).
3. Chạy paperTracking trong phiên mới. Có thể đặt paperTests=["nominal","wet","payload","noise","dlc1","dlc2","dlc3","dlc4","reverse"] hoặc chọn một tập con trước khi chạy. Các ca dùng chung tệp tham chiếu trong mỗi phép so sánh. Hàm paperPerturb áp dụng thay đổi vào mô hình trong bộ nhớ.
4. Chạy paperExport và paperChecks sau khi mô phỏng xong. Khi chạy lại, dùng cùng phiên bản mã nguồn và tách thư mục kết quả cũ nếu muốn giữ các lần chạy trước. Các tệp đầu ra trùng tên trong paper_results sẽ được cập nhật.
5. Chạy lệnh dưới đây với Python có NumPy và Matplotlib để tạo hình trong bài.

~~~powershell
python paperFigures.py D:/Code/TEX/Template/image
~~~

## Cách đọc kết quả

- Tệp plan*.mat lưu nghiệm, đường và tham chiếu. Tệp plan*.csv chứa thống kê, sai số ràng buộc và khuyết tật lớn nhất của phương trình động lực học sau chuẩn hóa. Peak1, Peak2 (kN) và End1, End2 (m) dùng hai bước RK4, tối đa 1 ms và 0,5 ms. End đo sai lệch vị trí khối tâm đầu kéo tại cuối quỹ đạo.
- Tệp <kịch bản>_<ca>.mat lưu runData và metrics. Tệp tracking_summary.csv tổng hợp các chỉ số tính ở chu kỳ 0,5 ms. Các tệp *_series.csv của mô phỏng bám lấy mỗi mẫu thứ mười để vẽ và giữ mẫu cuối.
- Với chuyển làn, Margin_kN và Exceedance_s chỉ đối chiếu với 3 kN. Không áp đặt giới hạn lực trong bài thử này. Speed_mps là tốc độ mục tiêu sau tăng tốc cho chuyển làn và tốc độ tham chiếu lớn nhất cho bài vào cua.
- Trong ca tăng tải, phần khối lượng tăng thêm thuộc khối lượng được treo. Chỉ mô hình xe dùng thông số tải mới. Trong ca nhiễu, bốn kênh tốc độ góc nhận nhiễu chuẩn độc lập 0,10 độ/s và độ lệch +0,05 độ/s, seed 1729. Dữ liệu trạng thái dùng để đánh giá lấy trước điểm chèn nhiễu.
- Cua đảo chiều gồm hai cung 60 độ bán kính danh định, nối bởi 10 m đường thẳng. Hình học dùng cùng hàm reversePose cho cả tối ưu và đánh giá. Điều kiện chiếu cục bộ của cầu sơ mi rơ moóc là sai số tiếp tuyến bằng 0 trong khoảng ±3 m quanh q-D.
- Các thời gian giải chỉ mô tả từng lần chạy. Nghiệm 3 kN danh định dùng vòng lặp gốc. Các nghiệm khác dùng cùng ràng buộc xếp theo nhóm trong CasADi để giảm số lần gọi MEX. Thứ tự ràng buộc, tải máy và phiên bản thư viện có thể làm thay đổi số vòng lặp và nghiệm cục bộ.

