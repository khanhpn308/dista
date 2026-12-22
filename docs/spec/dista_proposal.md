<!-- Auto-extracted reference mirror from docs/spec/dista_proposal.docx for agent spec-to-code lookup. Original DOCX is canonical for typography. -->

ĐỀ CƯƠNG KỸ THUẬT: HỆ THỐNG ĐO KHOẢNG CÁCH BỀ MẶT TƯỜNG BẰNG HỢP NHẤT SÓNG ÂM CHỦ ĐỘNG, QUANG LƯU VÀ QUÁN TÍNH TRÊN ĐIỆN THOẠI ANDROID

I. KHUNG TOÁN HỌC VÀ HỆ PHƯƠNG TRÌNH

1.1. Hệ quy chiếu và không gian trạng thái trên cửa sổ trượt (SWF)

Định nghĩa ba hệ tọa độ trực chuẩn thuận tay phải: hệ thế giới `{W}` có trục `z` hướng ngược vector trọng trường `g^{W}=(0,0,-g)^{⊤}`, hệ thân/IMU `{B}`, và hệ camera `{C}` liên kết cứng với `{B}` qua ngoại tham số `(R_{BC},p_{BC})`. Vị trí tâm loa và micro trong hệ `{B}` là hai vector cố định `p_{Bs},p_{Bm}∈R^{3}`, khoảng cách rò trực tiếp trên thân máy là `d_{sm}=∥p_{Bs}-p_{Bm}∥_{2}`.

Trạng thái của hệ tại khung khóa `k` gồm tư thế `T_{k}=(R_{k},p_{k})∈SE(3)` (từ `{B_{k}}` sang `{W}`), vận tốc tuyến tính `v_{k}∈R^{3}` và thiên lệch IMU `(b_{g,k},b_{a,k})∈R^{6}`. Mặt phẳng tường mục tiêu được tham số hóa tối giản theo dạng Hesse `π=(n,d)` với pháp tuyến đơn vị `n∈S^{2}` hướng từ tường ra ngoài và `d>0` thỏa mãn `n^{⊤}x=d` với mọi `x∈π`. Vector trạng thái tối ưu hóa trên cửa sổ trượt gồm `W` khung khóa và độ lệch đồng hồ âm–ảnh `δt`:

`X=(x_{0},x_{1},…,x_{W-1},π,δt),  x_{k}=(R_{k},p_{k},v_{k},b_{g,k},b_{a,k})`

Khoảng cách vuông góc từ tâm quang học camera tại khung khóa `k` tới bức tường:

`d_{⊥,k}=(d-n^{⊤}(p_{k}+R_{k}p_{BC}))`

Phép cập nhật gia số trên đa tạp được định nghĩa qua toán tử `X^←X^⊕δX` nhằm bảo toàn cấu trúc hình học không gian xoay và mặt cầu đơn vị:

`R_{k}←R_{k}Exp(δϕ_{k}),  n←Exp_{S^{2}}(n,B_{n}δξ_{π}),  u←u+δu`

trong đó `δϕ_{k}∈R^{3}`, `B_{n}∈R^{3×2}` là ma trận cơ sở trực chuẩn vuông góc với `n`, `δξ_{π}∈R^{2}` là nhiễu loạn trên không gian tiếp tuyến của `S^{2}`, và `u` đại diện cho các biến Euclid `(p_{k},v_{k},b_{g,k},b_{a,k},d,δt)`.

1.2. Mô hình tín hiệu và phần dư kênh sóng âm (Active Sonar)

Dạng sóng phát Up–Down LFM Chirp: Phát cặp xung quét tần tuyến tính ngược dấu liên tiếp trong dải `(f_{0},f_{0}+B)`, độ dài `T`, tốc độ quét `μ=B/T`:

`s_{+}(t)=w(t)cos(2π(f_{0}t+(1)/(2)μt^{2})),  s_{-}(t)=w(t)cos(2π((f_{0}+B)t-(1)/(2)μt^{2})),  t∈(0,T)`

với `w(t)` là cửa sổ Hann hoặc Tukey nhằm nén búp phụ sau lọc phối hợp.

Đáp ứng xung phòng (RIR) và mô hình nguồn ảnh (Image Source Model): Tín hiệu thu tại micro tuân theo phép tích chập `y(t)=(s*h)(t)+η(t)` với đáp ứng xung phòng `h(t)=i​α_{i}δ(t-τ_{i})`, bao gồm đường truyền trực tiếp (LOS), phản xạ bậc 1 từ tường mục tiêu và các tia phản xạ đa đường bậc 1, bậc 2 từ sàn, trần, bàn ghế. Tại thời điểm `t_{a}=t_{k}+δt`, vị trí loa và micro trong hệ `{W}` là `s(t_{a})=p(t_{a})+R(t_{a})p_{Bs}` và `m(t_{a})=p(t_{a})+R(t_{a})p_{Bm}`. Tọa độ nguồn ảnh ảo bậc 1 của loa qua mặt phẳng tường `π` được xác định bởi:

`s̃(t_{a};π)=s(t_{a})+2(d-n^{⊤}s(t_{a}))n`

Khử trễ phần mềm (Self-Recording) và triệt tiêu ghép cặp Range–Doppler: Do năng lượng tín hiệu đường truyền trực tiếp mạnh vượt trội so với tín hiệu phản xạ, đỉnh đầu tiên `τ_{dp}` luôn ứng với quãng đường cố định `d_{sm}` và hấp thụ toàn bộ độ trễ đệm ngẫu nhiên của hệ điều hành Android. Sau lọc thông dải `(f_{0},f_{0}+B)`, kiểm tra cờ vỡ tiếng `I_{clip}=I(max_{n}(y(n))<0.95A_{max})`, lọc phối hợp (Matched Filter) và lấy trung vị trên `M` cặp xung liên tiếp, thời gian bay (TOA) hiệu dụng được tính qua hai đỉnh Up–Chirp (`τ_{k}^{+}`) và Down–Chirp (`τ_{k}^{-}`):

`τ^_{echo,k}=(τ_{k}^{+}+τ_{k}^{-})/(2)-τ_{dp}+(d_{sm})/(c)`

Khi thiết bị di chuyển với vận tốc hướng tâm `v_{r}=-n^{⊤}v_{k}`, sai số dịch đỉnh do hiệu ứng Doppler trên hai xung có giá trị đối dấu `Δτ_{D}^{±}≈∓(f_{c})/(μ)(2v_{r})/(c)` (với `f_{c}=f_{0}+B/2`), do đó phép lấy trung bình triệt tiêu sai số Doppler bậc nhất, đồng thời hiệu `(τ_{k}^{-}-τ_{k}^{+})` cung cấp ước lượng kiểm chứng vận tốc hướng tâm `v^_{r}`.

Nội suy đỉnh cận mẫu (Parabolic Peak Interpolation): Từ chỉ số mẫu cực đại `n^{*}` trên đường bao tương quan chéo `E(n)=(y_{mf}(n))`, tính độ trễ cận mẫu:

`n^=n^{*}+(E(n^{*}-1)-E(n^{*}+1))/(2(E(n^{*}-1)-2E(n^{*})+E(n^{*}+1))),  τ^=(n^)/(f_{s})`

Phát hiện ứng viên đỉnh và chỉ số tin cậy: Áp dụng bộ phát hiện ngưỡng thích nghi phi tham số OS-CFAR trên đường bao tương quan chéo để trích xuất tập ứng viên `{τ^_{k,j}}` cùng tỉ số đỉnh trên búp phụ (Peak-to-Sidelobe Ratio):

`PSR_{k,j}=(P(τ^_{k,j})-μ_{side})/(σ_{side})`

Tách tia đa đường dưới giới hạn Rayleigh bằng khôi phục thưa `L_{1}`: Khi độ rộng nửa cực đại búp chính quanh cổng tìm kiếm bị giãn rộng bất thường (`FWHM>1.3 FWHM_{0}`, dấu hiệu hai tia phản xạ chồng lấp dưới khoảng cách phân giải Rayleigh), xây dựng từ điển mẫu xung dịch trễ trên lưới mịn `Φ=(s(τ_{1}),…,s(τ_{G}))` (`G≈50–100` trong đoạn cửa sổ cổng `y_{gate}`) và giải bài toán khôi phục thưa:

`α^=argminα(1)/(2)∥y_{gate}-Φα∥_{2}^{2}+λ_{1}∥α∥_{1}`

Thực thi thời gian thực bằng thuật toán Orthogonal Matching Pursuit (OMP) dừng sớm tại tối đa `S=3` tia để tách riêng độ trễ của tường mục tiêu khỏi vật cản đặt kề sát.

Bù sai số vật lý theo nhiệt độ và ngoại tham số loa–micro: Tốc độ âm thanh phụ thuộc nhiệt độ môi trường `T` (`​^{∘}C`):

`c(T)=331.3+0.606 T (m/s),  (Δd)/(d)=(Δc)/(c)≈0.176%/^{∘}C`

Hệ thống đọc cảm biến TYPE_AMBIENT_TEMPERATURE nếu thiết bị hỗ trợ; trường hợp không có cảm biến nhiệt độ, sử dụng `T_{0}=25^{∘}C` (`c_{0}=346.45 m/s`) kèm bất định `σ_{T}` đóng góp trực tiếp thành phần phương sai `σ_{τ,T}^{2}=((2r⋅0.606 σ_{T})/(c^{2}))^{2}` vào phương sai đo âm thanh. Khi xấp xỉ loa–micro đồng vị trí tại trung điểm `p_{Ba}=(1)/(2)(p_{Bs}+p_{Bm})` ở chế độ tổng quát đa máy (`r≥0.6 m`), sai số quãng đường bị chặn trên bởi:

`(Δr_{colloc})=sqrt(r^{2}+((d_{sm})/(2))^{2})-r≤(d_{sm}^{2})/(8r)`

Ở cự ly siêu gần `0.3–0.6 m`, sử dụng trực tiếp tọa độ vật lý `(p_{Bs},p_{Bm})` đã đo chuẩn trên thiết bị để giữ sai số hình học dưới `5 mm`.

Phần dư âm thanh (Acoustic Residual): Nội suy tuyến tính bậc 1 tư thế tại `t_{a}=t_{k}+δt` bằng `p(t_{a})≈p_{k}+v_{k}δt` và `R(t_{a})≈R_{k}Exp((ω̃_{k}-b_{g,k})δt)`. Thời gian truyền lý thuyết theo mô hình nguồn ảnh là `τ(X)=∥s̃(t_{a};π)-m(t_{a})∥_{2}/c`, cho phần dư vô hướng:

`r_{acou,k}(X)=τ^_{echo,k}-((s̃(t_{k}+δt;π)-m(t_{k}+δt))_{2})/(c)`

Phương sai nhiễu đo thích nghi được xác định động:

`σ_{acou,k}^{2}=([σ_{τ,0}^{2}(1+(κ_{psr})/(max(PSR_{k}-PSR_{min},ϵ)^{2}))+σ_{τ,T}^{2},, nếu I_{clip}=1 và PSR_{k}>PSR_{min}; +∞ (loại nhân tử),, ngược lại])`

1.3. Mô hình kênh thị giác (Inverse Compositional KLT và hình học mặt phẳng)

Bám đặc trưng bằng Inverse Compositional Lucas–Kanade: Trích xuất `K` đặc trưng cục bộ theo dõi qua chuỗi ảnh ngắn bằng KLT trên kim tự tháp ảnh. Biến thể Inverse Compositional giảm thiểu hàm sai số:

`minΔqx∈Ω​(T(W(x;Δq))-I(W(x;q)))^{2}`

với bước cập nhật ghép ngược `W(x;q)←W(x;q)∘W(x;Δq)^{-1}`, cho phép tính trước một lần gradient mẫu `∇T`, Jacobian biến dạng `((∂W)/(∂q))_{0}` và ma trận Hessian `H_{LK}` cho toàn bộ vòng lặp.

Phương trình trường vận tốc ảnh 3D và khử quay bằng Gyroscope: Với tọa độ điểm ảnh chuẩn hóa `u‾=(x,y,1)^{⊤}=K^{-1}(u,v,1)^{⊤}` có độ sâu `Z` trong hệ `{C}`, trường quang lưu liên hệ với vận tốc camera `(v_{C},ω_{C})` qua phương trình Longuet-Higgins và Prazdny:

`([ẋ; ẏ])=(1)/(Z)([-1, 0, x; 0, -1, y])v_{C}+([xy, -(1+x^{2}), y; 1+y^{2}, -xy, -x])ω_{C}`

Thay `ω_{C}=R_{BC}^{⊤}(ω̃-b_{g})` cho phép trừ trực tiếp thành phần quang lưu thuần quay, tách riêng thành phần tịnh tiến để xác nhận chiều tiến/lùi tương đối (`Ż/Z`) phục vụ lọc tia phản xạ đa đường của Sonar.

Ràng buộc mặt phẳng tường qua ma trận Homography và phần dư thị giác: Với điểm đặc trưng thứ `l` nằm trên bức tường `π` được theo dõi từ khung khóa `i` sang khung khóa `j`, phép biến đổi tọa độ chuẩn hóa tuân theo ma trận Homography cảm sinh bởi mặt phẳng:

`H_{ji}(X)=R_{C_{j}C_{i}}+(t_{C_{j}C_{i}}n_{C_{i}}^{⊤})/(d_{C_{i}})`

trong đó `R_{C_{i}}=R_{i}R_{BC}`, `p_{C_{i}}=p_{i}+R_{i}p_{BC}`, chuyển động tương đối giữa hai khung camera là `R_{C_{j}C_{i}}=R_{C_{j}}^{⊤}R_{C_{i}}` và `t_{C_{j}C_{i}}=R_{C_{j}}^{⊤}(p_{C_{i}}-p_{C_{j}})`, còn tham số mặt phẳng quy về hệ `{C_{i}}` là `n_{C_{i}}=R_{C_{i}}^{⊤}n` và `d_{C_{i}}=d-n^{⊤}p_{C_{i}}`. Phần dư chiếu lại 2 chiều viết trực tiếp theo `X` mà không đưa tọa độ điểm 3D vào vector trạng thái:

`r_{vis,ij}^{l}(X)=([x_{j}^{l}; y_{j}^{l}])-π_{proj}(H_{ji}(X)u‾_{i}^{l}),  π_{proj}((a,b,c)^{⊤})=([a/c; b/c])`

Trọng số suy biến kết cấu ảnh: Tính ma trận Structure Tensor `M_{l}=x∈Ω_{l}​∇I(x)∇I(x)^{⊤}` và trị riêng nhỏ nhất `λ_{min}(M_{l})`. Hiệp phương sai đo thị giác được co giãn theo kết cấu cục bộ `Σ_{vis,l}=σ_{px}^{2}(1+(λ_{0})/(λ_{min}(M_{l})))I_{2}` và loại bỏ điểm khi `λ_{min}(M_{l})<λ_{th}`.

1.4. Mô hình quán tính (On-Manifold IMU Preintegration)

Phép đo thô của con quay hồi chuyển và gia tốc kế tại thời điểm `t` trong hệ `{B}`:

`ω̃_{t}=ω_{t}+b_{g,t}+η_{g,t},  ã_{t}=R_{t}^{⊤}(a_{t}-g^{W})+b_{a,t}+η_{a,t}`

với nhiễu trắng Gaussian `η_{g}∼N(0,Σ_{g})`, `η_{a}∼N(0,Σ_{a})` và mô hình bước đi ngẫu nhiên cho bias `ḃ_{g}=η_{bg}`, `ḃ_{a}=η_{ba}`.

Tích phân trước các mẫu IMU tốc độ cao giữa hai khung khóa `i` và `j` trên đa tạp `SO(3)` để tạo ràng buộc tương đối độc lập với tư thế đầu `T_{i}`:

`ΔR̃_{ij}=m=ij-1Exp((ω̃_{m}-b‾_{g,i})Δt)`

`Δṽ_{ij}=m=ij-1ΔR̃_{im}(ã_{m}-b‾_{a,i})Δt,  Δp̃_{ij}=m=ij-1(Δṽ_{im}Δt+(1)/(2)ΔR̃_{im}(ã_{m}-b‾_{a,i})Δt^{2})`

Hiệp phương sai `Σ_{imu,ij}∈R^{15×15}` được lan truyền đệ quy theo mô hình nhiễu tuyến tính hóa `η_{Δi,m+1}=A_{m}η_{Δi,m}+B_{m}η_{d,m}`, đồng thời cập nhật hậu nghiệm bậc 1 khi bias thay đổi `(δb_{g},δb_{a})` bằng các ma trận Jacobian giải tích mà không tích phân lại. Vector phần dư IMU 15 chiều `r_{imu,ij}=(r_{ΔR}^{⊤},r_{Δv}^{⊤},r_{Δp}^{⊤},r_{b_{g}}^{⊤},r_{b_{a}}^{⊤})^{⊤}`:

`r_{ΔR}=Log((ΔR̃_{ij}Exp(J_{ΔR}^{b_{g}}δb_{g,i}))^{⊤}R_{i}^{⊤}R_{j})`

`r_{Δv}=R_{i}^{⊤}(v_{j}-v_{i}-g^{W}Δt_{ij})-(Δṽ_{ij}+J_{Δv}^{b_{g}}δb_{g,i}+J_{Δv}^{b_{a}}δb_{a,i})`

`r_{Δp}=R_{i}^{⊤}(p_{j}-p_{i}-v_{i}Δt_{ij}-(1)/(2)g^{W}Δt_{ij}^{2})-(Δp̃_{ij}+J_{Δp}^{b_{g}}δb_{g,i}+J_{Δp}^{b_{a}}δb_{a,i})`

`r_{b_{g}}=b_{g,j}-b_{g,i},  r_{b_{a}}=b_{a,j}-b_{a,i}`

1.5. Quy trình khởi tạo trạng thái (Initialization / Bootstrapping)

Xây dựng điểm khởi tạo `X^{(0)}` trước khi kích hoạt bộ giải SWF gồm hai bước:

Khởi tạo quán tính (`0.3–0.5 s` đầu):

Khi thiết bị gần tĩnh (`∥ω̃∥<ω_{th}`): tính trực tiếp `b_{g,0}=(1)/(N)∑ω̃_{m}` và vector trọng trường đo `a‾_{0}=(1)/(N)∑ã_{m}`. Xác định `R_{0}` sao cho `R_{0}a‾_{0}` trùng phương `-g^{W}` (khóa roll và pitch, đặt yaw `=0`), gán `p_{0}=0`, `v_{0}=0`, `b_{a,0}=0`, `δt_{0}=0`.

Khi thiết bị đang chuyển động trên tường đủ vân: giải bài toán bình phương tối thiểu hiệu chuẩn `b_{g,0}` bằng cách khớp xoay tương đối giữa thị giác và tích phân trước con quay hồi chuyển `ΔR̃_{k,k+1}` trên cửa sổ khởi tạo.

Khởi tạo mặt phẳng `π_{0}=(n_{0},d_{0})` theo trạng thái kết cấu ảnh:

Nhánh tường đủ vân (`λ_{min}(M)≥λ_{th}`): ước lượng ma trận Homography `H_{ji}` bằng RANSAC từ các cặp điểm KLT, phân rã SVD chọn nghiệm vật lý `(n_{C_{0}},t/d_{C_{0}})` thỏa mãn `n_{C_{0}}^{⊤}e_{3}<0` và đồng nhất với xoay IMU `ΔR̃_{ij}`. Quy đổi `n_{0}=R_{C_{0}}n_{C_{0}}` và ấn định tỉ lệ tuyệt đối từ đỉnh Sonar hợp lệ đầu tiên (`PSR>PSR_{min}`): `d_{0}=(cτ^_{echo,0})/(2)+n_{0}^{⊤}p_{C_{0}}`.

Nhánh tường trắng trơn (`λ_{min}(M)<λ_{th}`): khởi tạo vuông góc với trục quang học `n_{0}=-R_{C_{0}}e_{3}`, tính `d_{0}` trực tiếp từ `τ^_{echo,0}` và gán phương sai tiên nghiệm lớn trên không gian tiếp tuyến `S^{2}` (`σ_{ξ_{0}}≈20^{∘}`) để SWF hiệu chỉnh `n` khi xuất hiện chuyển động ngang.

1.6. Lõi ước lượng chính: Sliding-Window Factor Graph (SWF) trên `SE(3)`

Ước lượng trạng thái theo chuẩn cực đại hậu nghiệm (MAP) trên cửa sổ trượt `W` khung khóa:

`X^=argminX((r_{p}-H_{p}X)_{2}^{2}+(i,j)∈B​(r_{imu,ij}(X))_{Σ_{imu,ij}}^{2}+(i,j,l)∈V​ρ_{H}((r_{vis,ij}^{l}(X))_{Σ_{vis,l}}^{2})+k∈A​ρ_{C}((r_{acou,k}(X)^{2})/(σ_{acou,k}^{2})))`

Các cơ chế trong vòng lặp SWF:

Tiên nghiệm biên hóa (Marginalization Prior): Khi khung khóa mới vào cửa sổ, khung khóa cũ nhất cùng các nhân tử gắn với nó được biên hóa bằng phép bù Schur thành nhân tử tiên nghiệm `(r_{p},H_{p})`, giữ kích thước bài toán ở `O(1)` đồng thời bảo toàn thông tin tỉ lệ và quỹ đạo quá khứ. Nếu khung kế cuối không phải khung khóa, loại bỏ phép đo thị giác của nó và giữ nguyên nhân tử IMU nối tiếp để duy trì tính thưa của hệ.

Cổng liên kết dữ liệu đa đường (Motion-Guided Ellipsoidal Gating): Với mỗi tập ứng viên đỉnh `{τ^_{k,j}}` từ OS-CFAR, chỉ chọn đỉnh rơi vào cổng khoảng cách thống kê Mahalanobis so với dự đoán trạng thái hiện tại `r_{acou,k,j}^{2}/S_{k}≤γ_{χ^{2}}` (với `S_{k}=J_{acou,k}P_{k}J_{acou,k}^{⊤}+σ_{acou,k}^{2}`) và đồng nhất dấu biến thiên độ trễ với vận tốc hướng tâm `-n^{⊤}v_{k}/c`.

Hàm mất mát bền vững: Sử dụng hàm Huber `ρ_{H}` cho phần dư thị giác và hàm Cauchy đuôi nặng `ρ_{C}(s)=c_{0}^{2}ln(1+s/c_{0}^{2})` cho phần dư Sonar nhằm triệt tiêu tác động của tia đa đường lọt cổng hoặc tạp âm xung phi Gaussian.

Giải tối ưu Levenberg–Marquardt trên đa tạp: Tại mỗi vòng lặp, giải hệ phương trình chuẩn thưa:

`(J^{⊤}WJ+λdiag(J^{⊤}WJ))δX=-J^{⊤}Wr,  X^←X^⊕δX`

cho đến khi `∥δX∥<ε` hoặc đạt tối đa 3–5 vòng lặp.

1.7. Ma trận Jacobian giải tích và phép biên hóa Schur Complement

Ký hiệu `(a)_{×}` là ma trận phản đối xứng của vector `a∈R^{3}`. Các ma trận Jacobian được khai triển nhất quán theo phép nhiễu loạn phải trên đa tạp ở Mục 1.1.

Jacobian phần dư âm thanh `r_{acou,k}=τ^_{echo,k}-∥q∥_{2}/c`: Đặt ma trận phản xạ gương `M_{π}=I-2nn^{⊤}`, vector đường truyền ảnh ảo `q=M_{π}s-m+2dn` và vector đơn vị `e_{q}=q/∥q∥_{2}`. Vận tốc tức thời của loa và micro là `ṡ=v_{k}+R_{k}(ω^_{k})_{×}p_{Bs}` và `ṁ=v_{k}+R_{k}(ω^_{k})_{×}p_{Bm}`:

`(∂r_{acou,k})/(∂p_{k})=(2)/(c)(e_{q}^{⊤}n)n^{⊤},  (∂r_{acou,k})/(∂v_{k})=(2δt)/(c)(e_{q}^{⊤}n)n^{⊤},  (∂r_{acou,k})/(∂d)=-(2)/(c)(e_{q}^{⊤}n)`

`(∂r_{acou,k})/(∂δϕ_{k})=(1)/(c)e_{q}^{⊤}(M_{π}R_{k}(p_{Bs})_{×}-R_{k}(p_{Bm})_{×}),  (∂r_{acou,k})/(∂δt)=-(1)/(c)e_{q}^{⊤}(M_{π}ṡ-ṁ)`

`(∂r_{acou,k})/(∂δξ_{π})=-(2)/(c)e_{q}^{⊤}((d-n^{⊤}s)I-ns^{⊤})B_{n}`

Jacobian phần dư thị giác `r_{vis,ij}^{l}`: Biểu diễn tương đương phép chiếu Homography qua giao điểm 3D của tia `v_{i}=R_{C_{i}}u‾_{i}^{l}` với mặt phẳng tường `π`: `Z_{i}=(d-n^{⊤}p_{C_{i}})/(n^{⊤}v_{i})`, `P_{W}=p_{C_{i}}+Z_{i}v_{i}`, `P_{C_{j}}=R_{C_{j}}^{⊤}(P_{W}-p_{C_{j}})`, `P_{B_{i}}=p_{BC}+Z_{i}R_{BC}u‾_{i}^{l}` và ma trận chiếu xiên `Π_{i}=I-(v_{i}n^{⊤})/(n^{⊤}v_{i})`. Khi đó `(∂r_{vis})/(∂δX)=-J_{proj}(P_{C_{j}})(∂P_{C_{j}})/(∂δX)` với `J_{proj}((a,b,c)^{⊤})=(1)/(c)([1, 0, -a/c; 0, 1, -b/c])` và các khối đạo hàm:

`(∂P_{C_{j}})/(∂p_{j})=-R_{C_{j}}^{⊤},  (∂P_{C_{j}})/(∂δϕ_{j})=R_{BC}^{⊤}(R_{j}^{⊤}(P_{W}-p_{j}))_{×}`

`(∂P_{C_{j}})/(∂p_{i})=R_{C_{j}}^{⊤}Π_{i},  (∂P_{C_{j}})/(∂δϕ_{i})=-R_{C_{j}}^{⊤}Π_{i}R_{i}(P_{B_{i}})_{×}`

`(∂P_{C_{j}})/(∂d)=(R_{C_{j}}^{⊤}v_{i})/(n^{⊤}v_{i}),  (∂P_{C_{j}})/(∂δξ_{π})=-((R_{C_{j}}^{⊤}v_{i})P_{W}^{⊤}B_{n})/(n^{⊤}v_{i})`

Jacobian phần dư quán tính `r_{imu,ij}`: Khai triển trên `SO(3)` và không gian vị trí Euclid:

`(∂r_{ΔR})/(∂δϕ_{i})=-J_{r}^{-1}(r_{ΔR})R_{j}^{⊤}R_{i},  (∂r_{ΔR})/(∂δϕ_{j})=J_{r}^{-1}(r_{ΔR})`

`(∂r_{Δv})/(∂δϕ_{i})=(R_{i}^{⊤}(v_{j}-v_{i}-g^{W}Δt_{ij}))_{×},  (∂r_{Δv})/(∂δv_{i})=-R_{i}^{⊤},  (∂r_{Δv})/(∂δv_{j})=R_{i}^{⊤}`

`(∂r_{Δp})/(∂δϕ_{i})=(R_{i}^{⊤}(p_{j}-p_{i}-v_{i}Δt_{ij}-(1)/(2)g^{W}Δt_{ij}^{2}))_{×},  (∂r_{Δp})/(∂δp_{i})=-R_{i}^{⊤},  (∂r_{Δp})/(∂δp_{j})=R_{i}^{⊤},  (∂r_{Δp})/(∂δv_{i})=-R_{i}^{⊤}Δt_{ij}`

Các khối đạo hàm theo bias `(δb_{g,i},δb_{a,i})` lần lượt là `(-J_{Δv}^{b_{g}},-J_{Δv}^{b_{a}},-J_{Δp}^{b_{g}},-J_{Δp}^{b_{a}})` và `(∂r_{ΔR})/(∂δb_{g,i})=-J_{r}^{-1}(r_{ΔR})Exp(r_{ΔR})^{⊤}J_{r}(J_{ΔR}^{b_{g}}δb_{g,i})J_{ΔR}^{b_{g}}`.

Biên hóa Schur Complement và trích xuất tiên nghiệm FEJ: Khi trượt khung khóa cũ `X_{m}` ra khỏi cửa sổ, gom toàn bộ nhân tử nối với `X_{m}` và tập biến giữ lại liên kết với nó `X_{r}`, tuyến tính hóa quanh điểm chốt `X‾` thành hệ chuẩn `ΛδX=-g`:

`([Λ_{mm}, Λ_{mr}; Λ_{rm}, Λ_{rr}])([δX_{m}; δX_{r}])=-([g_{m}; g_{r}])`

Thực hiện phép bù Schur để khử `δX_{m}`:

`Λ_{p}=Λ_{rr}-Λ_{rm}Λ_{mm}^{-1}Λ_{mr},  g_{p}=g_{r}-Λ_{rm}Λ_{mm}^{-1}g_{m}`

Phân rã trị riêng đối xứng `Λ_{p}=UΣU^{⊤}` (triệt tiêu các trị riêng `σ_{i}<ε_{svd}` để bảo toàn không gian nhân bất biến) và dựng lại nhân tử tiên nghiệm theo quy tắc First-Estimates Jacobian (FEJ):

`H_{p}=Σ^{1/2}U^{⊤},  r_{p,0}=Σ^{-1/2}U^{⊤}g_{p},  r_{p}(X^_{r})=r_{p,0}+H_{p}(X^_{r}⊖X‾_{r})`

1.8. Phát hiện đổi mặt phẳng và tái khởi tạo cục bộ (Plane-Switch & Partial Reset)

Hệ thống kích hoạt tái khởi tạo mặt phẳng tường khi một trong ba điều kiện sau xảy ra liên tiếp trong `N_{fail}=3` khung khóa:

Đứt gãy hình học thị giác: Ảnh đủ vân (`λ_{min}(M)≥λ_{th}`) nhưng tỷ lệ điểm inlier khớp với `H_{ji}` tụt xuống `ρ_{inlier}<0.4`.

Nhảy bậc âm thanh nhất quán: Kênh Sonar sạch (`I_{clip}=1,PSR_{k}>PSR_{min}`) nhưng liên tục vi phạm cổng thống kê `r_{acou,k}^{2}/S_{k}>γ_{χ^{2}}` với cùng dấu và độ lệch khoảng cách ổn định (`(Δd^)<5 cm` giữa `N_{fail}` xung).

Bùng nổ phần dư chuẩn hóa: Chỉ số `χ_{dof}^{2}=(1)/(N_{dof})∑∥r∥_{Σ}^{2}>τ_{reset}`.

Khi kích hoạt Partial Reset, hệ thống giữ nguyên trạng thái động học hiện tại `(R_{k},p_{k},v_{k},b_{g},b_{a})` và `δt` đã hội tụ, xóa bỏ nhân tử tiên nghiệm biên hóa `(r_{p},H_{p})` cùng các nhân tử gắn với `π_{cũ}`, và gọi lại quy trình khởi tạo `π_{0}` tại khung hiện tại.

1.9. Phân tích tính quan sát được và cận sai số lý thuyết (CRLB và ZZB)

Tính quan sát được và tính nhất quán: Trong hệ VINS thuần túy (camera + IMU), tồn tại 4 hướng không quan sát được gồm 3 bậc tịnh tiến toàn cục và 1 bậc xoay quanh vector trọng trường `g^{W}`. Khi bổ sung mặt phẳng tường `π=(n,d)` và nhân tử Sonar `r_{acou}`:

Khoảng cách tuyệt đối `d` và thang đo mét quan sát được ngay cả khi thiếu gia tốc lớn hoặc thiếu vân ảnh nhờ `∂r_{acou}/∂d=-(2)/(c)(e_{q}^{⊤}n)≠0`.

Trong trường hợp tường trắng trơn (`I_{vis}=0`), đạo hàm riêng theo độ lệch đồng hồ là `∂r_{acou}/∂δt≈-(2n^{⊤}v_{k})/(c)`. Điều kiện cần để ma trận thông tin có hạng đầy đủ trên bộ biến `(d,n,δt)` là quỹ đạo cửa sổ trượt phải có chuyển động tịnh tiến biến thiên khác 0 theo phương `n` (tách `δt` khỏi `d`) và theo hai phương vuông góc với `n` (xác định pháp tuyến `n` qua hình học nguồn ảnh).

Quy tắc First-Estimates Jacobian (FEJ) trên nhân tử biên hóa bảo toàn không gian nhân của các hướng không quan sát được (tịnh tiến song song mặt tường và xoay quanh `g^{W}`), ngăn hiện tượng quá tự tin hiệp phương sai.

Ma trận thông tin Fisher (FIM) và cận sai số lý thuyết: Do tính độc lập điều kiện của nhiễu đo giữa các kênh, ma trận thông tin Fisher tổng hợp có tính cộng tuyến tính và xác lập cận dưới Cramér–Rao cho vector tham số `θ`:

`I(θ)=I_{vis}(θ)+I_{acou}(θ)+I_{imu}(θ)+I_{prior}(θ),  C_{θ^}≽I(θ)^{-1}`

Đối với kênh Sonar sử dụng xung thực LFM Chirp trong nhiễu trắng AWGN ở vùng SNR cao, phương sai ước lượng độ trễ `τ^` bị chặn dưới bởi:

`σ_{τ^,CRLB}^{2}≥(1)/(4π^{2}χ_{out}β_{rms}^{2}),  β_{rms}=(B)/(sqrt(12))`

trong đó `χ_{out}` là tỉ số SNR đầu ra bộ lọc phối hợp và `β_{rms}` là băng thông hiệu dụng bình phương trung bình của xung LFM phổ phẳng. Trên toàn miền SNR bao gồm vùng SNR thấp xuất hiện nhảy đỉnh giả, cận dưới chặt hơn được cho bởi cận Ziv–Zakai (ZZB) cho tín hiệu thực:

`σ_{τ^,ZZB}^{2}≥(T_{gate}^{2})/(12)erfc(sqrt((χ_{out})/(4)))+(1)/(4π^{2}χ_{out}β_{rms}^{2})Γ((3)/(2),(χ_{out})/(4sqrt(2)))`

Nhánh Visual–Inertial vừa đóng góp hạng dương `I_{vis}+I_{imu}` vào FIM, vừa thu hẹp trực tiếp độ rộng cổng tìm kiếm `T_{gate}`, làm suy giảm số hạng sai số tiên nghiệm `(T_{gate}^{2})/(12)erfc(⋅)` tại vùng SNR thấp.

1.10. Mô hình đối chứng nội bộ: Adaptive Error-State EKF (ESKF)

Sử dụng cùng không gian trạng thái đơn khung `x_{k}={R_{k},p_{k},v_{k},b_{g},b_{a},n,d,δt}` với vector sai số tiếp tuyến `δx_{k}∈R^{19}`, ma trận Jacobian `H_{k}` từ Mục 1.7 và cùng quy tắc cập nhật phương sai nhiễu thích nghi `R_{k}` (theo PSR, clipping và Structure Tensor):

Dự đoán theo IMU: Tích phân trạng thái danh định `x̌_{k}=f(x^_{k-1},ω̃,ã)` và lan truyền hiệp phương sai `P̌_{k}=F_{k-1}P^_{k-1}F_{k-1}^{⊤}+G_{k-1}Q_{d}G_{k-1}^{⊤}`.

Cập nhật trên đa tạp theo dạng Joseph:

`S_{k}=H_{k}P̌_{k}H_{k}^{⊤}+R_{k},  K_{k}=P̌_{k}H_{k}^{⊤}S_{k}^{-1}`

`δx^_{k}=K_{k}e_{k},  x^_{k}=x̌_{k}⊕δx^_{k},  P^_{k}=(I-K_{k}H_{k})P̌_{k}(I-K_{k}H_{k})^{⊤}+K_{k}R_{k}K_{k}^{⊤}`

II. CÁCH TRIỂN KHAI NGHIÊN CỨU

2.1. Giai đoạn 1 — Mô phỏng toán học và kiểm chứng hội tụ (Python)

Xây dựng môi trường phòng hộp 3D theo phương pháp nguồn ảnh bậc 1 và bậc 2, gồm mặt phẳng tường mục tiêu và các mặt phản xạ nhiễu (sàn, trần, tường bên, vật cản) với hệ số phản xạ và suy hao phụ thuộc tần số.

Sinh đồng bộ dữ liệu tổng hợp có kiểm soát: quỹ đạo 6-DoF của tay cầm (chậm, rung tự nhiên, tiến/lùi, xoay cổ tay), tín hiệu âm thanh `48 kHz` với các mức SNR từ `-5 dB` đến `+25 dB`, tạp âm xung và clipping, mật độ đặc trưng ảnh từ `0` (tường trắng trơn) đến `150` điểm, nhiễu/bias IMU và độ lệch đồng hồ `δt∈(-50,+50) ms`.

Thực thi bộ giải SWF theo phương pháp Monte-Carlo (tối thiểu 100 lượt/cấu hình), vẽ đường cong RMSE thực nghiệm theo SNR và mật độ kết cấu để đối chiếu trực tiếp với đường cận lý thuyết CRLB/ZZB và kiểm định tính nhất quán hiệp phương sai NEES.

2.2. Giai đoạn 2 — Thu thập dữ liệu thô đồng bộ trên Android (Logger APK)

Kênh âm thanh: Triển khai bằng C++ NDK dùng thư viện Google Oboe (AAudio) ở chế độ song công toàn phần (full-duplex), tần số lấy mẫu `f_{s}=48 kHz`, nguồn thu ép cứng UNPROCESSED để vô hiệu hóa AEC/NS/AGC, gắn dấu thời gian phần cứng trên CLOCK_MONOTONIC.

Kênh hình ảnh và IMU: Đọc khung ảnh thô YUV_420_888 (`640×480`, `30 fps`) qua Camera2 API, tự động đọc ma trận nội tại từ LENS_INTRINSIC_CALIBRATION (hoặc suy diễn từ tiêu cự, kích thước cảm biến và SCALER_CROP_REGION), tắt chống rung điện tử EIS và khử nhiễu phần mềm khi thiết bị hỗ trợ. Thu mẫu gia tốc kế và con quay hồi chuyển ở tần số tối đa (`200–400 Hz`) trên cùng mốc CLOCK_MONOTONIC.

Hiệu chuẩn phần cứng ban đầu: Quét tín hiệu sin/chirp trong dải `15–22 kHz` trên từng dòng máy thử nghiệm để lập đồ thị đáp tuyến suy hao loa–micro và chốt dải băng thông tối ưu `(f_{0},f_{0}+B)` riêng cho từng model; đo ngoại tham số hình học `(p_{Bs},p_{Bm},p_{BC})` và hiệu chuẩn Camera–IMU bằng công cụ Kalibr.

Hệ đo chuẩn (Ground Truth): Sử dụng máy đo khoảng cách laser sai số `≤1 mm` gắn đồng trục trên giá kẹp cố định điện thoại hoặc đặt trên ray trượt cơ khí có thước chia vị trí và thước góc nghiêng số để ghi nhận đồng thời `d_{⊥}^{gt}` và góc tới `θ^{gt}`.

2.3. Giai đoạn 3 — Thử nghiệm offline và hiệu chỉnh chuỗi xử lý

Kiểm chứng độc lập từng khối trên bộ log thật bằng Python: độ ổn định đỉnh Direct Path `τ_{dp}`, hiệu quả bù Doppler của cặp Up–Down Chirp ở dải vận tốc tay `0.1–0.5 m/s`, hiệu năng loại đỉnh đa đường bằng OS-CFAR + gating chuyển động, tách tia chồng lấp bằng OMP, khử quay quang lưu bằng gyroscope, độ hội tụ của `δt` và phản ứng của cơ chế Partial Reset khi đổi mặt phẳng.

Tinh chỉnh kích thước cửa sổ trượt `W∈{5,8,10,15}`, tham số ngưỡng hàm mất mát Huber/Cauchy, độ dài xung `T∈{20,30,40} ms` và số xung gộp `M∈{3,5,8}` theo đánh đổi giữa độ chính xác và độ trễ.

2.4. Giai đoạn 4 — Đóng gói thời gian thực trong APK Android

Chuyển toàn bộ chuỗi xử lý sang C++17 (Android NDK) theo kiến trúc ba luồng độc lập:

Luồng Audio DSP ưu tiên thời gian thực (Oboe callback và worker): Phát cặp Up–Down Chirp, lọc thông dải IIR/FIR, kiểm tra clipping, tính tương quan chéo qua FFT (PFFFT/FFTW tối ưu ARM NEON), nội suy cận mẫu, chạy OS-CFAR (và OMP khi giãn búp chính), đẩy tập ứng viên `(τ^_{k,j},PSR_{k,j})` vào hàng đợi khóa vòng.

Luồng Vision và IMU Preintegration (`30 Hz` / `200+ Hz`): Tích phân trước IMU trên `SO(3)`, theo dõi Inverse Compositional KLT, tính Structure Tensor, chọn khung khóa mới dựa trên độ dịch chuyển thị sai hoặc chu kỳ thời gian.

Luồng SWF Backend (`10–20 Hz`): Nhận nhân tử IMU, thị giác và ứng viên Sonar đã qua gating; giải Levenberg–Marquardt thưa bằng thư viện Eigen kết hợp biên hóa Schur Complement (FEJ) và giám sát Partial Reset; xuất `d_{⊥,k}` cùng độ bất định `σ_{d,k}` ra giao diện chụp ảnh.

2.5. Ma trận kịch bản thực nghiệm, đối chứng (Baseline) và cắt bỏ thành phần (Ablation Study)

| Hạng mục | Cấu hình thiết kế thực nghiệm |
| --- | --- |
| Biến vật liệu bề mặt | Tường sơn nước trắng trơn (phẳng, ít vân); kính/gạch men bóng (phản xạ gương mạnh, phản chiếu ảnh giả); tường gỗ/gạch thô (đủ vân, phản xạ tốt); rèm vải/xốp tiêu âm (đủ vân, hút âm mạnh). |
| Biến hình học | Cự ly `d_{⊥}∈{0.4; 0.8; 1.2; 1.8; 2.5; 3.2; 4.0} m`; góc tới `θ∈{0^{∘},15^{∘},30^{∘},45^{∘}}`; bố trí bàn/vật cản lệch ngang tạo đa đường; kịch bản xoay chuyển sang bức tường thứ hai kiểm tra Partial Reset. |
| Biến môi trường âm học | Phòng kín tĩnh (`∼35 dBA`); tiếng nói chuyện (`60–65 dBA`); tiếng quạt thổi gần (`65–70 dBA`); tiếng xe cộ/tạp âm phố (`75–80 dBA`); âm xung đột ngột (vỗ tay, va chạm kim loại). |
| Đa dạng phần cứng | Tối thiểu 3 dòng máy Android khác phân khúc (khác vị trí loa–micro, khác đáp tuyến tần số trên `18 kHz` và khác chất lượng cảm biến IMU). |
| Hệ thống đối chứng (Baselines) | (B1) Active Sonar thuần (Matched Filter + Direct Path); (B2) Monocular Optical Flow + IMU (VIO thuần); (B3) Hợp nhất chuyển mạch ngưỡng cứng (if/else); (B4) Adaptive ESKF sử dụng cùng dữ liệu đầu vào; (B5) ARCore Depth API trên các thiết bị hỗ trợ. |
| Cắt bỏ thành phần (Ablation) | So sánh SWF đầy đủ khi lần lượt tắt: (A1) Up–Down bù Doppler; (A2) Motion-Guided gating đa đường; (A3) Hàm mất mát bền vững Cauchy; (A4) Ước lượng trực tuyến `δt`; (A5) Quy tắc FEJ khi biên hóa; (A6) Khôi phục thưa OMP dưới giới hạn Rayleigh. |

2.6. Bộ chỉ số đánh giá định lượng

Độ chính xác khoảng cách và pháp tuyến: `RMSE_{d}`, `MAE_{d}`, sai số phân vị thứ 95 (`P95_{d}`), sai số góc pháp tuyến tường (độ), tỷ lệ mẫu ngoại lai (sai số vượt `5 cm` hoặc `5%`).

Hiệu quả thống kê và tính nhất quán: Tỉ số hiệu quả so với cận lý thuyết (`RMSE_{d}/sqrt(CRLB_{d})` và so với ZZB), sai số bình phương chuẩn hóa trung bình (NEES), tỷ lệ suy biến (failure rate) trong tình huống tường trắng trơn và môi trường ồn lớn.

Hiệu năng thời gian thực trên thiết bị: Độ trễ xử lý từng khối (ms), độ trễ đầu–cuối, tốc độ cập nhật (Hz), mức chiếm dụng CPU (%) và bộ nhớ RAM (MB).

III. CHỨNG MINH TÍNH KHẢ THI KỸ THUẬT

3.1. Giới hạn phân giải, nén xung và độ chính xác tiệm cận lý thuyết

Xét cấu hình vận hành trên phần cứng Android phổ thông với `f_{s}=48 kHz`, tốc độ âm thanh `c=343 m/s` (ở `20^{∘}C`), dải xung LFM `16–20 kHz` (`B=4 kHz`), độ dài xung `T=40 ms`:

Bước lượng tử hóa lấy mẫu: Mỗi mẫu âm thanh tương ứng khoảng cách khứ hồi `Δd_{s}=(c)/(2f_{s})=(343)/(2×48000)≈3.57 mm`. Kết hợp nội suy đỉnh parabol (Mục 1.2), độ phân giải đọc đỉnh đạt mức dưới `1 mm`.

Độ phân giải tách tia (Rayleigh): Hai tia phản xạ phân tách trực tiếp bằng Matched Filter khi chênh lệch quãng đường lớn hơn `ΔR=(c)/(2B)=(343)/(2×4000)≈4.29 cm`. Khi vật cản nằm sát tường dưới `4.29 cm`, nhánh khôi phục thưa `L_{1}`/OMP và hàm mất mát bền vững xử lý tách tia chồng lấp.

Độ lợi nén xung (Processing Gain): Tích thời gian–băng thông đạt `T⋅B=0.04×4000=160`, cho độ lợi khuếch đại SNR đầu ra bộ lọc phối hợp:

`G_{MF}=10log_{10}(T⋅B)≈22.04 dB`

Kết hợp gộp `M=5` xung liên tiếp (tổng thời gian `0.2 s`), độ lợi tích lũy bổ sung đạt `5–7 dB` đối với nhiễu không tương quan và loại bỏ tạp âm xung tức thời bằng phép lấy trung vị.

Cận dưới sai số khoảng cách từ CRLB: Với băng thông hiệu dụng `β_{rms}=B/sqrt(12)≈1154.7 Hz`, cận dưới độ lệch chuẩn khoảng cách đơn xung của tín hiệu thực là:

`σ_{d,CRLB}=(c)/(2)σ_{τ^,CRLB}=(c)/(4πβ_{rms}sqrt(χ_{out}))`

Tại `χ_{out}=20 dB` (`χ_{out}=100`): `σ_{d,CRLB}≈2.36 mm`. Tại `χ_{out}=10 dB` (`χ_{out}=10`): `σ_{d,CRLB}≈7.47 mm`. Khi tối ưu đồng thời trên cửa sổ trượt `W=10` khung khóa, phương sai lý thuyết tiếp tục giảm theo tỉ lệ `∼1/sqrt(W)`, chứng tỏ giới hạn vật lý hoàn toàn hỗ trợ độ chính xác mức milimét đến dưới `1–2 cm`.

3.2. Ngân sách tín hiệu âm học (Acoustic Link Budget)

Đối với phản xạ gương trên bức tường phẳng có kích thước lớn hơn nhiều bước sóng (`λ≈1.9 cm` ở `18 kHz`), nguồn ảnh ảo cách micro quãng đường `2r`, áp suất âm suy giảm theo `1/(2r)` (công suất giảm theo `1/(2r)^{2}`):

`SNR_{out}(r) (dB)=SNR_{0}(r_{0})-20log_{10}((r)/(r_{0}))-2α_{air}(f)(r-r_{0})+20log_{10}(Γ(θ))+G_{dir}(θ)+G_{MF}`

Tại `r=3.0 m` so với mốc tham chiếu `r_{0}=0.5 m`: suy hao lan truyền hình học `20log_{10}(3.0/0.5)≈15.6 dB`; suy hao hấp thụ không khí ở `18–20 kHz` (`20^{∘}C`, độ ẩm `50%`, `α_{air}≈0.5 dB/m`) là `2.5 dB`; suy hao phản xạ tường sơn/bê tông (`(Γ)≈0.85–0.95`) tối đa `1.5 dB`. Tổng suy hao tăng thêm khoảng `19.6 dB` được bù đắp bởi `G_{MF}≈22 dB` cùng độ lợi gộp đa xung, duy trì `χ_{out}` trên ngưỡng tuyến tính của ZZB trong phạm vi đo mục tiêu `0.3–3.5 m`.

3.3. Chặn sai số trôi IMU trong cửa sổ trượt

Với sai lệch ước lượng góc nghiêng so với trọng trường `δϕ=1^{∘}≈0.0175 rad`, thành phần trọng trường lọt vào gia tốc tịnh tiến là `δa=gsin(δϕ)≈0.171 m/s^{2}`, tạo sai số tích phân kép `Δp(t)=(1)/(2)δa t^{2}`:

Sau `t=5.0 s` không neo: `Δp≈2.14 m` (phân kỳ).

Giữa hai lần cập nhật nhân tử Sonar ở tần số `5–10 Hz` (`Δt=0.1–0.2 s`): `Δp≈0.85–3.4 mm`.

Nhờ các nhân tử `r_{acou}` neo trực tiếp khoảng cách tuyệt đối dọc cửa sổ trượt ngắn kết hợp ước lượng liên tục `(b_{g},b_{a})`, sai số tích phân kép bị chặn chặt ở mức milimét và không tích tụ theo thời gian.

3.4. Chứng minh tính bổ trợ qua cấu trúc dương của ma trận thông tin Fisher

Xét tính khả nghịch của ma trận thông tin tổng hợp `I(θ)=I_{vis}+I_{acou}+I_{imu}+I_{prior}` trong hai trạng thái suy biến cực đoan:

Tường trắng trơn (`λ_{min}(M_{l})→0`): `Σ_{vis,l}^{-1}→0⟹I_{vis}→0`. Khi đó `I_{acou}=k​σ_{acou,k}^{-2}J_{acou,k}^{⊤}J_{acou,k}` đóng góp giá trị dương chặt `(4cos^{2}θ)/(c^{2}σ_{acou}^{2})` trên phần tử ứng với `d`, giữ cho `Var(d^)` bị chặn trên hữu hạn.

Môi trường clipping hoặc tường tiêu âm (`PSR_{k}<PSR_{min}`): `σ_{acou,k}^{-2}=0⟹I_{acou}=0`. Khi đó `I_{vis}+I_{imu}+I_{prior}` duy trì tính xác định dương trên khoảng cách tường thông qua ràng buộc Homography kết hợp tỉ lệ mét lưu giữ trong nhân tử tiên nghiệm biên hóa `I_{prior}` từ các khung khóa trước.

3.5. Ngân sách tính toán thời gian thực trên CPU ARM Android

| Khối xử lý | Tham số vận hành | Độ phức tạp | Thời gian ước tính (1 nhân ARM Cortex-A7x, C++ NEON) |
| --- | --- | --- | --- |
| Audio DSP (Band-pass + FFT Matched Filter + OS-CFAR) | `N=4096` mẫu, `f_{s}=48 kHz`, `10 Hz` | `O(NlogN)` | `0.2–0.5 ms/chu kỳ` |
| Inverse Compositional KLT + Structure Tensor | Ảnh `640×480`, kim tự tháp 3 tầng, `K=100` điểm, cửa sổ `15×15` | `O(K⋅(Ω))` | `2.5–5.0 ms/khung` |
| IMU Preintegration trên `SO(3)` | `200–400 Hz` | `O(1)` mỗi mẫu | `<0.2 ms/khung khóa` |
| SWF Backend (Levenberg–Marquardt + Schur Marginalization) | `W=10` khung khóa (`dim(X)=154`), 3–5 vòng lặp, Hessian thưa | `O(W⋅15^{3})` | `3.0–8.0 ms/khung khóa` |

Tổng tải tính toán dưới `15 ms` trên CPU ARM phổ thông bảo đảm tốc độ cập nhật thời gian thực `20–30 Hz` mà không cần GPU hoặc NPU.

3.6. Sai số vật lý hệ thống và miền biên hoạt động

Định lượng sai số vật lý còn dư:

Bất định nhiệt độ môi trường `ΔT=±5^{∘}C` khi thiếu cảm biến nhiệt độ gây sai số tỷ đối `≈±0.88%` (tương ứng `±1.76 cm` ở `r=2.0 m`).

Xấp xỉ đồng vị trí loa–micro với `d_{sm}≤0.15 m` có sai số chặn trên `(Δr_{colloc})≤5.6 mm` tại `r=0.5 m`, `≤2.8 mm` tại `r=1.0 m`, và `≤1.4 mm` tại `r=2.0 m`.

Điều kiện biên suy biến không khả thi:

Bề mặt đồng thời trắng trơn tuyệt đối và hút âm hoàn toàn.

Nguồn âm cường độ cực đại gây bão hòa kéo dài bộ chuyển đổi ADC micro (`I_{clip}=0` liên tục) đồng thời mất kết cấu ảnh.

Góc tới vượt ngưỡng phản xạ gương hữu ích (`θ>50^{∘}–60^{∘}`) làm tia phản xạ bậc 1 không quay về micro.

Thiết bị Android cắt cứng đáp tuyến phần cứng trên `16 kHz` và không hỗ trợ nguồn thu UNPROCESSED.

IV. DANH SÁCH TÀI LIỆU THAM KHẢO THEO MODULE

Module A — Xử lý sóng âm, mô hình phòng và Active Sonar

Allen, J. B., & Berkley, D. A. (1979). Image method for efficiently simulating small-room acoustics. Journal of the Acoustical Society of America, 65(4), 943–950.

Dokmanić, I., Parhizkar, R., Walther, A., Lu, Y. M., & Vetterli, M. (2013). Acoustic echoes reveal room shape. Proceedings of the National Academy of Sciences (PNAS), 110(30), 12186–12191.

Knapp, C. H., & Carter, G. C. (1976). The Generalized Correlation Method for Estimation of Time Delay. IEEE Transactions on Acoustics, Speech, and Signal Processing, 24(4), 320–327.

Peng, C., Shen, G., Zhang, Y., Li, Y., & Tan, K. (2007). BeepBeep: A High Accuracy Acoustic Ranging System using COTS Mobile Devices. Proceedings of ACM SenSys, 1–14.

Richards, M. A. (2022). Fundamentals of Radar Signal Processing (3rd ed.). McGraw Hill.

Wang, W., Liu, A. X., & Sun, K. (2016). Device-Free Gesture Tracking Using Acoustic Signals (LLAP). Proceedings of ACM MobiCom, 82–94.

Yun, S., Chen, Y.-C., Zheng, H., Qiu, L., & Mao, W. (2017). Strata: Fine-Grained Acoustic-based Device-Free Tracking. Proceedings of ACM MobiSys, 15–28.

Module B — Optical Flow, hình học chuyển động và Visual–Inertial Odometry

Baker, S., & Matthews, I. (2004). Lucas-Kanade 20 Years On: A Unifying Framework: Part 1. International Journal of Computer Vision, 56(3), 221–255.

Forster, C., Carlone, L., Dellaert, F., & Scaramuzza, D. (2016). On-Manifold Preintegration for Real-Time Visual-Inertial Odometry. IEEE Transactions on Robotics, 33(1), 1–21.

Longuet-Higgins, H. C., & Prazdny, K. (1980). The interpretation of a moving retinal image. Proceedings of the Royal Society of London B, 208(1173), 385–397.

Lucas, B. D., & Kanade, T. (1981). An Iterative Image Registration Technique with an Application to Stereo Vision. Proceedings of IJCAI, 674–679.

Qin, T., Li, P., & Shen, S. (2018). VINS-Mono: A Robust and Versatile Monocular Visual-Inertial State Estimator. IEEE Transactions on Robotics, 34(4), 1004–1020.

Module C — Nhóm Lie, SWF Factor Graph, tính quan sát được và lý thuyết ước lượng

Barfoot, T. D. (2024). State Estimation for Robotics (2nd ed.). Cambridge University Press.

Dellaert, F., & Kaess, M. (2017). Factor Graphs for Robot Perception. Foundations and Trends in Robotics, 6(1–2), 1–139.

Hesch, J. A., Kottas, D. G., Bowman, S. L., & Roumeliotis, S. I. (2014). Consistency Analysis and Improvement of Vision-aided Inertial Navigation. IEEE Transactions on Robotics, 30(1), 158–176.

Kay, S. M. (1993). Fundamentals of Statistical Signal Processing, Volume I: Estimation Theory. Prentice Hall.

Solà, J., Deray, J., & Atchuthan, D. (2018; rev. 2021). A micro Lie theory for state estimation in robotics. arXiv:1812.01537.

Module D — Giao tiếp âm thanh độ trễ thấp trên Android

Google Oboe Library (https://github.com/google/oboe). Thư viện C++ NDK bao bọc AAudio/OpenSL ES cho phát–thu song công `48 kHz` chế độ UNPROCESSED.

