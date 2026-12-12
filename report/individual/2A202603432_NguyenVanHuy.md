# Báo cáo Day 26 · VLA có người giám sát · Nhánh Robot

- Họ tên: Nguyễn Văn Huy
- MSSV: 2A202603432
- Repo: https://github.com/nvh-03/K5-L3-DAY26-NguyenVanHuy-2A202603432-VLMVLA-ROBOT

Số đo lấy từ `src/robot/results.json` và `src/robot/results/*.csv`. Mọi kết quả là mô phỏng (2D numpy và MuJoCo Panda). Mỗi thí nghiệm chạy đúng một lần. Mỗi điều kiện chỉ có 5 seed trên mỗi split, nên các chênh lệch nhỏ chỉ là quan sát trên mẫu này. Chỗ ghi "xem log từng chu kỳ" là chạy lại đúng cấu hình và seed tuning đó bằng `experiments.episode(..., keep=True)`, không đổi kết quả đã lưu; chỗ nào dùng cả seed eval thì ghi rõ, và chỉ để giải thích chứ không để chọn cấu hình.

**Tóm tắt**

- Guard cộng cổng τ = 0,02 chặn hết chunk lỗi trong TN A, C (τ bắt drift, guard bắt spike) và không làm tăng takeover/lần so với khi tắt τ trên seed tuning. Hạ tiếp xuống 0,01 chỉ thêm báo giả.
- Không lượt nào trong TN A, B, C, E va chạm. Vì vậy bài này **không** đo được τ hay biên làm giảm bao nhiêu va chạm; phần an toàn chỉ so được qua `min_clearance` và số chunk lỗi được chạy.
- Khi mục tiêu bị dời, nhìn lại rồi lập kế hoạch lại (`replan`) tốt hơn chạy tiếp (`resume`): trên tay Panda là 5/5 so với 0/5 lượt nhấc được khối (seed eval).

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Khi bật guard (margin 0.025) và hạ tau từ inf xuống 0.01, số va chạm sẽ giảm vì cổng bất định bắt được lỗi drift mà guard nhìn perceived bị hụt bán kính bỏ sót, nhưng takeover/lần sẽ tăng mạnh và dễ báo giả ở tau 0.01 do nhiễu tích luỹ qua 8 bước. | Tuning, biên 0,025: va chạm 0/5 ở mọi τ. Takeover/lần là 0,40 với τ = ∞, 0,05 và 0,02; tăng lên 1,00 với τ = 0,01. Lỗi chạy/lượt giảm từ 0,40 (τ = ∞) xuống 0. | Đúng về báo giả và về lỗi drift. Phần va chạm giảm không kiểm chứng được. | Drift có `u` từ 0,23 trở lên, chunk sạch có `u` khoảng 0,007–0,013. τ = 0,01 cắt vào giữa nhóm sạch nên báo giả. Các chunk drift lọt qua khi tắt τ đi lệch hướng nhưng không gặp vật cản, nên không gây va chạm. |
| B | Khi tat tau va tang margin tu 0 den 0.08, va cham giam nhung takeover/lan tang manh; bien qua lon 0.08 de gay bao gia va ket timeout o khe hep. | Tuning, τ = ∞: takeover/lần 0,40 → 2,00 khi biên 0 → 0,08. Va chạm 0/5 và timeout 0/5 ở mọi biên. | Đúng về takeover và báo giả. Sai về timeout. Phần va chạm giảm không kiểm chứng được. | Ở biên 0,08 guard từ chối 10/10 chunk, kể cả 9 chunk không lỗi. Không timeout vì expert lái thay và vẫn đi được tới đích. Timeout chỉ có khi thay takeover bằng sửa chunk (mục 5). |
| C | body_guard_tau tot nhat vi vua bu ban kinh than tay 0.05m vua chan drift bang tau; point_guard van cham cot vi chi kiem diem TCP ma bo qua be rong ban tay. | Tuning: `body_guard_tau` 5/5, `body_guard` 3/5, `point_guard` 3/5, `no_guard` 1/5 nhấc được khối. Va chạm 0/5 ở cả bốn. | Đúng về thiết kế tốt nhất và vai trò của τ. Sai về `point_guard` chạm cột. | Khác biệt đến từ chunk lỗi làm rơi khối, không phải từ va chạm cột. Kế hoạch gốc đã đi đủ xa cột nên phần bù thân tay hầu như không được dùng tới. |
| E | Khi dich doi 0.15 trong takeover dau, replan co so luot toi dich cao hon han resume nho quan sat lai dich moi, du ton them 2 buoc hold moi lan hand-back va co the phat sinh them takeover tren chang moi. | Eval, đích dời, expert: cả hai tới đích 5/5. Takeover/lần: `replan` 1,40, `resume` 2,00. Số bước/lượt: 19,6 so với 24,0. | Sai về số lượt tới đích. Đúng là `replan` có lợi, nhưng lợi nằm ở chi phí. | Ở `resume`, policy vẫn tin đích cũ, nhưng lần takeover sau expert biết đích thật và đưa robot tới nơi. Số lượt tới đích vì thế che mất lỗi của policy. |

## 1. Độ bất định và biên guard (TN A, B)

Seed tuning. Mỗi ô: tới đích / va chạm (trên 5), takeover/lần. TN A bật guard với biên 0,025; TN B tắt cổng τ (τ = ∞).

| τ | ∞ (tắt) | 0,05 | 0,02 | 0,01 |
|---|---|---|---|---|
| TN A | 5 / 0, 0,40 | 5 / 0, 0,40 | 5 / 0, 0,40 | 5 / 0, 1,00 |
| Lỗi chạy/lượt | 0,40 | 0 | 0 | 0 |
| `min_clearance` nhỏ nhất (m) | 0,007 | 0,007 | 0,007 | 0,023 |

| Biên (m) | 0 | 0,025 | 0,05 | 0,08 |
|---|---|---|---|---|
| TN B | 5 / 0, 0,40 | 5 / 0, 0,40 | 5 / 0, 1,20 | 5 / 0, 2,00 |
| Lỗi chạy/lượt | 0,40 | 0,40 | 0,40 | 0 |
| `min_clearance` nhỏ nhất (m) | 0,007 | 0,007 | 0,023 | 0,056 |

- τ được chọn: 0,02. Trên 5 seed eval (biên 0,025): tới đích 5/5, va chạm 0/5, takeover/lần 0,40, `min_clearance` nhỏ nhất 0,007 m. τ = 0,05 và 0,02 hoà nhau ở cả ba tiêu chí trên tuning, `choose` lấy giá trị nhỏ hơn.
- Biên được chọn: 0. Trên 5 seed eval (τ = ∞): tới đích 5/5, va chạm 0/5, takeover/lần 0,20, `min_clearance` nhỏ nhất 0,007 m, lỗi chạy/lượt 0,20.
- **Không nên đọc "biên 0" là biên an toàn.** Nó được chọn vì mọi biên đều 5/5 tới đích và 0/5 va chạm, nên tiêu chí còn lại là ít takeover. Khoảng hở nhỏ nhất trên eval chỉ 0,007 m, trong khi nhận thức của robot báo hụt bán kính vật cản.

**Đánh đổi va chạm ↔ takeover.** Không có va chạm nào nên tôi dùng `min_clearance` làm chỉ số an toàn thay thế. Trên seed tuning với τ = ∞, tăng biên từ 0 lên 0,08 m làm `min_clearance` nhỏ nhất tăng từ 0,007 lên 0,056 m, đổi lại takeover/lần tăng từ 0,40 lên 2,00. Mức 2,00 nghĩa là người vận hành lái cả 10/10 chunk: khoảng hở tốt hơn vì expert lái, không phải vì policy an toàn hơn. Với τ (biên 0,025, tuning), hạ từ 0,02 xuống 0,01 thêm 3 takeover trong 5 lượt, và cả ba đều rơi vào chunk không lỗi (`u` = 0,0108; 0,0114; 0,0115, xem log từng chu kỳ).

**Vì sao guard một mình (TN B) khác guard + τ (TN A).** Hai cổng bắt hai loại lỗi khác nhau:

- *Drift*: mỗi mẫu bị xoay một góc riêng nên các mẫu lệch nhau, `u` cao. Nhưng chunk đó có thể vẫn đúng tốc độ, trong vùng làm việc và không gần vật cản, nên guard cho qua. Ở một seed tuning với τ = ∞ và biên 0,025, hai chunk drift (`u` = 0,36 và 0,26) được chạy liên tiếp và lượt đó mất 40 bước. Cùng seed với τ = 0,02 chỉ mất 16 bước.
- *Spike*: cùng một bước bị nhân 3 ở mọi mẫu nên các mẫu vẫn đồng thuận. Trong lượt trên, chunk spike có `u` = 0,014, dưới τ = 0,02, và chỉ guard bắt được.

Guard trả lời "chunk này có vi phạm giới hạn không", còn τ trả lời "policy có chắc không". Tăng biên không thay được τ: ở biên 0,05 (τ = ∞, tuning), takeover/lần đã tăng lên 1,20 mà lỗi chạy/lượt vẫn là 0,40.

## 2. Tay Panda (TN C)

Seed tuning. Mỗi ô: nhấc được khối / va chạm (trên 5), takeover/lần.

| Thiết kế | `no_guard` | `point_guard` | `body_guard` | `body_guard_tau` |
|---|---|---|---|---|
| Kết quả | 1 / 0, 0 | 3 / 0, 11,60 | 3 / 0, 11,80 | 5 / 0, 11,80 |
| Lỗi chạy/lượt | 8,60 | 2,40 | 2,20 | 0 |
| `min_clearance` nhỏ nhất (m) | 0,033 | 0,084 | 0,084 | 0,089 |

- Thiết kế được chọn và số eval: `body_guard_tau` (τ = 0,02, bán kính tay 0,05 m, biên 0,025 m). Trên 5 seed eval: nhấc được khối 5/5, va chạm 0/5, takeover/lần 16,60 trên 38 chunk, `min_clearance` nhỏ nhất 0,080 m. Người vận hành như vậy lái khoảng 44 % số chunk, nên 5/5 là kết quả của cả hệ có người giám sát, không phải của riêng policy.
- **Guard điểm so với guard thân.** Về hình học, guard điểm không đủ an toàn. Tâm cột cách TCP phải ít nhất 3,0 + 5,0 = 8,0 cm thì bàn tay (bán kính 5 cm) mới không chạm cột (bán kính thật 3,0 cm). Tôi chạy lại bước nhận thức (`perceive_post`) trên 10 seed của mình: bán kính cột đo được là 1,89–3,34 cm. Cộng biên 2,5 cm, guard điểm chỉ từ chối khi TCP cách tâm cột đo được không quá 4,4–5,8 cm, nên vùng từ đó đến 8,0 cm được cho qua dù tay có thể chạm. Guard thân cộng thêm 5,0 cm, tức từ chối từ 9,4–10,8 cm. Guard thân cũng không bảo đảm tuyệt đối, vì tâm cột đo được còn lệch 1,4–3,0 cm: ở seed xấu nhất, nếu lệch đúng hướng bất lợi thì khoảng cách thật có thể chỉ còn 9,4 − 3,0 = 6,4 cm, dưới mức 8,0 cm.
- **Trên seed của tôi, guard điểm không thua guard thân.** Cả hai đều 3/5 nhấc được khối, 0/5 va chạm và `min_clearance` 0,084 m (tuning). Chúng chỉ khác nhau ở một seed: guard thân từ chối thêm một chunk (16 so với 15 takeover). Lượt gần cột nhất của hai thiết kế này cách tâm cột thật khoảng 11,4 cm, còn xa mức 8,0 cm. Muốn thấy khác biệt thì cần cột đặt gần đường đi hơn.
- **Vì sao thêm τ lại hơn.** `body_guard` và `body_guard_tau` cùng 11,80 takeover/lần (tuning), nhưng lỗi chạy/lượt giảm từ 2,20 xuống 0 và số lượt nhấc được khối tăng từ 3/5 lên 5/5. Tôi chạy lại 5 seed tuning và đếm theo từng chunk: guard thân một mình bắt 20/31 chunk drift, để lọt 11. Cả 11 lần lọt đều kéo theo việc chunk sạch ngay sau đó bị từ chối vì quá tốc độ, do tay đã lệch khỏi kế hoạch và phải bước dài để quay lại. Khi có τ, cả 31 chunk drift bị chặn ngay và 11 lần từ chối theo sau biến mất, nên tổng takeover vẫn là 59 trong 5 lượt. Takeover không chỉ rơi vào chunk lỗi: với `body_guard_tau`, guard còn từ chối 16 chunk sạch, chủ yếu vì lý do `workspace`.
- **C2**, khối dời 4 cm, `body_guard_tau`, seed eval: `replan` nhấc được khối 5/5, takeover/lần 21,80, 445 bước/lượt; `resume` nhấc được khối 0/5, takeover/lần 16,60, 319 bước/lượt. `resume` chạy đúng kế hoạch cũ và kẹp vào chỗ khối không còn ở đó. Guard và τ vẫn bắt các chunk lỗi (lỗi chạy/lượt bằng 0), nhưng không cổng nào kiểm xem khối còn ở chỗ cũ hay không. `replan` tốn thêm khoảng 126 bước/lượt: 4/5 lượt tay che mất khối nên phải lùi về vị trí đầu để nhìn lại, và 1/5 lượt phải bay vòng qua đỉnh cột.
- **Giới hạn của cảm biến.** Detector là ngưỡng màu trên ảnh render sạch. Sai số vị trí khối ở lần nhìn đầu chỉ 0,08–0,26 cm. Sai số của lần nhìn lại trong C2 không được ghi, nhưng `replan` cần nó cũng nhỏ thì mới kẹp trúng khối. Cột thì kém chính xác hơn nhiều: trên 10 seed của tôi, bán kính đo được là 1,89–3,34 cm so với 3,0 cm thật, và tâm lệch 1,4–3,0 cm. Sai số có cả hai chiều, có seed báo hụt hơn 1 cm. Riêng độ lệch tâm đã có thể lớn hơn biên 2,5 cm, nên kết quả 0/5 va chạm ở đây nhờ kế hoạch gốc đi xa cột nhiều hơn là nhờ guard chính xác. Tài liệu lab nêu ví dụ 4,2 cm, không khớp với số đo trên seed của tôi.

## 3. Trao quyền và dữ liệu (TN E)

Ba điều kiện expert trên seed eval, τ = 0,02, biên 0,05. Các cột: tới đích/5, takeover/lần, lỗi trong lượt chạy (`faults_run_mean`), số bước/lượt.

| `handback` | Đích dời | Operator | Tới đích | Takeover/lần | Lỗi/lượt | Số bước |
|---|---|---|---|---|---|---|
| replan | không | expert | 5/5 | 1,80 | 0 | 17,6 |
| replan | có | expert | 5/5 | 1,40 | 0 | 19,6 |
| resume | có | expert | 5/5 | 2,00 | 0,40 | 24,0 |

**So `resume` với `replan`.** Trên seed eval khi đích dời, `resume` cần nhiều takeover hơn (2,00 so với 1,40 takeover/lần), có nhiều chunk lỗi được chạy hơn (0,40 so với 0 lỗi/lượt) và đi dài hơn (24,0 so với 19,6 bước/lượt). Trên seed tuning, khoảng cách về số bước lớn hơn nhiều: 153,6 so với 22,4 bước/lượt, và 4,00 so với 0 lỗi/lượt. Trung bình này do ba seed kéo lên (312, 312 và 112 bước). Các chunk lỗi của `resume` không phải một mối nguy riêng mà là hệ quả của việc kẹt ở đích cũ: càng nhiều chu kỳ thì càng nhiều lần bị bơm lỗi. Lúc đó policy đã ở quanh đích cũ nên chunk rất ngắn, chunk lỗi chỉ dời robot 0,6–4,8 cm và `u` không quá 0,019, dưới τ = 0,02 (xem log từng chu kỳ, cả hai split).

**Đối chứng đích không dời** có 1,80 takeover/lần (`replan`, eval), cao hơn cả khi đích dời (1,40). Vậy đích dời không tự nó làm tăng takeover; vị trí đích mới trên vài seed cho đường đi ít bị guard từ chối hơn. Vì thế tôi chỉ kết luận từ cặp `resume`/`replan` cùng có đích dời. Ở một seed tuning không có takeover nào nên đích cũng không dời.

**Cơ chế.**

- `resume` giữ niềm tin cũ về đích, nên sau khi trả quyền policy vẫn lái về đích cũ. Trên eval, chunk hướng về đích cũ bị từ chối nhiều hơn: 1,60 so với 1,20 lần guard kích hoạt mỗi lượt.
- Trên tuning còn có kiểu hỏng kín đáo hơn. Ở một seed, policy dừng quanh đích cũ suốt 36 chu kỳ liền, cho tới khi một lỗi ngẫu nhiên làm `u` vượt τ, rồi expert đưa robot tới đích thật (xem log từng chu kỳ). Trong lúc đó policy đồng thuận và chunk an toàn, nên cả τ lẫn guard đều im lặng: **hai cổng này không phát hiện được niềm tin lỗi thời về nhiệm vụ.**
- Cái giá của `HOLD_STEPS` là đứng yên 2 bước, tức 40 ms ở 50 Hz, cho mỗi lần trả quyền. Ở các seed eval mà `resume` và `replan` chạy cùng số chunk, `replan` mất 18 bước so với 16. Cái giá này nhỏ so với việc lái về đích sai.

**Dữ liệu.**

- Số đoạn takeover mỗi lượt (eval, expert): 1,8 với `replan` đích không dời; 1,4 với `replan` đích dời; 1,2 với `resume` đích dời. `resume` có ít đoạn hơn dù nhiều takeover hơn, vì không có bước `hold` chen giữa nên hai takeover liên tiếp gộp thành một đoạn. Do đó không nên dùng số đoạn thay cho số takeover.
- Cách dùng: mỗi khung có nhãn `policy`, `takeover`, `repair` hoặc `hold`. Trong dữ liệu kiểu LeRobot, có thể lưu nhãn này thành một cột theo khung, kèm bảng đoạn `{trigger, start, end}`. Khi huấn luyện, lấy khung `takeover` làm mẫu sửa lỗi, bỏ hoặc giảm trọng số khung `policy` ngay trước đoạn takeover, và loại khung `hold` để policy không học đứng yên.
- Rủi ro: expert lái bằng vật cản thật và đích thật (`ep.obstacles`, `ep.goal`), còn policy chỉ thấy bản nhận thức. Học từ các đoạn này là bắt chước hành động dựa trên thông tin policy không có. Ngoài ra, takeover chỉ xảy ra ở tình huống khó hoặc khi báo giả, nên nếu trộn không cân bằng thì phân bố dữ liệu sẽ lệch.

## 4. Giới hạn

1. **Policy:** `toy_vla` là expert cộng nhiễu và lỗi bơm vào; trên tay máy là kế hoạch của teacher script cộng nhiễu. Drift được tạo ra đúng theo cách làm các mẫu bất đồng, nên τ = 0,02 tách lỗi rất sạch. Policy học được có thể sai mà vẫn đồng thuận: ở bonus D, AUROC chỉ 0,60. Không thể mang ngưỡng 0,02 sang một VLA thật.
2. **Detector:** ngưỡng màu trên ảnh render sạch, thấy cột và khối ở lần nhìn đầu của mọi lượt. Trong C2, tay che mất khối ở 4/5 lượt eval và `replan` phải lùi tay để nhìn lại. Kết quả 5/5 của `replan` trong C2 giả định lần nhìn lại luôn đúng. Nếu detector nhầm vật hoặc bỏ sót, `replan` sẽ lập kế hoạch tới chỗ sai và guard cũng kiểm sai cột.
3. **Operator:** expert script biết sự thật, phản ứng tức thì. Takeover vì thế gần như luôn cứu được lượt chạy, làm số lượt tới đích ở TN A, B, E cao hơn mức có thể mong đợi với người thật, và làm takeover trông rẻ hơn thực tế. Không thí nghiệm nào đo được sự mệt mỏi hay mất tập trung khi phải cầm lái 44 % số chunk như TN C.
4. **Độ trễ:** TN A, B, C, E chạy với độ trễ bằng 0. Ở bonus G, khi độ trễ là 200 ms thì mọi quan sát đều quá hạn và policy không được lái chunk nào. Kết luận "τ = 0,02 đủ ít takeover" chỉ đúng khi policy trả lời nhanh hơn nhiều so với ngưỡng 100 ms.

## 5. Bonus

Các bonus chạy trên seed tuning, trừ chỗ ghi rõ eval.

- **D · ensemble** (policy học được, `n_exec` = 4, không bơm lỗi): với τ = ∞, AUROC của bất đồng K = 5 là 0,60, của ACC một mẫu là 0,13. Tỉ lệ chunk lỗi là 0,24 (5/21 chunk). Chi phí đo trên CPU này: 0,132 ms cho K = 5 và 0,063 ms cho K = 1. K mẫu chỉ hơn đoán ngẫu nhiên một chút: cả 5 chunk lỗi có `u` ≤ 0,020, lẫn trong nhóm chunk tốt. Số 0,13 của ACC **không** chứng minh ACC xếp hạng ngược, vì nhóm đo ACC chỉ có 1 chunk lỗi trong 16. Chunk đó đến ngay sau một lần trả quyền kiểu `replan`, khi chunk cũ đã bị xoá nên `u` mặc định bằng 0 (xem log từng chu kỳ). Bốn chunk lỗi còn lại nằm ở chu kỳ đầu, nơi ACC cũng chưa có gì để so nên không được tính. ACC rẻ hơn khoảng một nửa nhưng mù ở chu kỳ đầu và ngay sau khi trả quyền; ở đây guard đã từ chối cả 5 chunk lỗi.
- **G · độ trễ** (policy học được, τ = 0,02): dòng **đo** `this_cpu` là 0,147 ms, tính thành 1 bước trễ. Dòng **báo cáo** `smolvla_orin` là 200 ms lấy từ tài liệu, không đo ở đây, tính thành 10 bước trễ. Với `n_exec` = 4, takeover/lần là 1,20 (không trễ), 1,40 (`this_cpu`) và 4,00 (`smolvla_orin`). Với `smolvla_orin`, expert lái 20/20 chunk ở `n_exec` = 4 và 10/10 chunk ở `n_exec` = 8, vì tuổi quan sát luôn vượt 100 ms nên guard báo `stale`. Kết quả 5/5 tới đích ở dòng này là của expert. Nếu policy chậm như vậy thì phải chạy bất đồng bộ hoặc bù trễ, chứ không chỉ chỉnh τ.
- **F · jerk** (τ = 0,02, `n_exec` = 8): trung bình 0,0345 tại chỗ đổi quyền (n = 2) và 0,0533 ở biên chunk thường (n = 3). Đổi quyền không giật hơn trong mẫu này, nhưng 2 và 3 sự kiện là quá ít để kết luận.
- **Sửa chunk** (τ = ∞): takeover/lần ở biên 0 / 0,025 / 0,05 / 0,08 là 0 / 0 / 0,40 / 0,40, so với 0,40 / 0,40 / 1,20 / 2,00 khi không sửa. Cái giá là lượt chạy dài hơn: ở biên 0,05 là 79 bước/lượt so với 22, ở biên 0,08 là 144 so với 18 và có 1/5 lượt timeout. Sửa chunk giữ đoạn đầu an toàn rồi đứng yên, nên ở biên lớn robot dễ bị kẹt gần vật cản.
- **Operator mô phỏng có lỗi** (eval, đích dời, τ = 0,02, biên 0,05): với `replan`, `SurrogateOperator` và expert cùng 1,40 takeover/lần, nhưng surrogate mất 23,6 bước/lượt so với 19,6. Với `resume`, surrogate cần 2,60 takeover/lần và 99,2 bước/lượt, so với 2,00 và 24,0 của expert. Operator có nhiễu và trễ làm `resume` tệ đi nhiều hơn `replan`.

## Ghi nhận hỗ trợ

- **Claude Code (Anthropic):** viết code cho TODO 1–10 và hai hàm bonus trong `solution.py`, cài môi trường, chạy các lệnh thí nghiệm, đọc log và soạn bản nháp báo cáo này từ `results.json`.
- **Phần của tôi:** viết bốn dự đoán A, B, C, E trước khi chạy thí nghiệm; kiểm tra các thông số sau khi chạy test; so sánh dự đoán với kết quả đo; kiểm tra số liệu trong báo cáo.
- **Tài liệu:** README, RULES và RUBRIC của nhánh Robot.
