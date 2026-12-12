# Báo cáo Day 26 · Lái xe hai hệ có người giám sát · Nhánh AV

- Họ tên: Nguyễn Văn Huy
- MSSV: 2A202603432
- Repo: https://github.com/nvh-03/K5-L3-DAY26-NguyenVanHuy-2A202603432-VLMVLA-ROBOT/tree/develop-AV (nhánh git `develop-AV`)

Số đo lấy từ `src/av/results.json` và `src/av/results/*.csv`. Mọi kết quả là mô phỏng trên AI20K-AV-SIM (ToyVLM tiêm lỗi, người lái expert, giao thông kịch bản). Mỗi thí nghiệm chạy đúng một lần, mỗi điều kiện 5 seed trên mỗi split, nên chênh lệch 1/5 lượt chỉ là quan sát trên mẫu này. Chỗ ghi "xem log" là chạy lại đúng cấu hình và seed đó để đọc từng đề xuất. Việc này chỉ để giải thích, không để chọn cấu hình, và không đổi kết quả đã lưu.

**Tóm tắt**

- Cổng τ bắt lỗi `unsure` (AUROC 0,89) nhưng mù với lỗi `confident` (AUROC 0,33). Guard cũng chỉ chặn được một phần nhỏ lỗi `confident`.
- Cổng tuổi 1,5 s bắt đầu đổi kết quả ở độ trễ 1 s và làm người lái cầm lái 84 % số bước. Ở 2 s, hệ 2 gần như không được lái.
- `resume` gây nhiều takeover hơn `replan` trong TN E, vì kế hoạch cũ đã quá hạn ngay khi trả quyền.
- Guard chỉ nhìn TTC với xe phía trước, nên không thấy xe vượt từ phía sau. Đây là kiểu va chạm hay gặp nhất trong các lượt tôi đọc log.

## 0. Dự đoán so với kết quả

| TN | Dự đoán (chép từ `results.json`) | Kết quả đo | Đúng / sai | Vì sao |
|---|---|---|---|---|
| A | Khi bật guard và hạ tau từ inf xuống 0.2, takeover/lần sẽ tăng còn va chạm giảm vì cổng tau bắt được lỗi unsure (các mẫu bất đồng), nhưng vẫn bỏ sót lỗi confident do mọi mẫu cùng đồng thuận sai và phải nhờ guard xử lý. | Tuning, guard mặc định: takeover/lần 6,20 (τ = ∞) → 7,40 (τ = 0,2). Va chạm 0/5 ở mọi τ. AUROC `unsure` 0,89, `confident` 0,33. | Đúng về takeover và loại lỗi. Phần va chạm giảm không kiểm chứng được. Chỉ đúng một phần về việc guard xử lý `confident`. | Guard mặc định đã đưa va chạm về 0/5 ngay cả khi tắt τ. Guard chỉ từ chối lỗi `confident` khi nó vi phạm làn hay khoảng cách, nên phần lớn vẫn lọt. |
| B | Khi tắt cổng tau, lane_ttc3 là guard tốt nhất vì vừa chặn sai làn, xe chiếm làn và xe chậm phía trước để giảm va chạm, còn ngưỡng lớn như lane_ttc4.5 dễ báo động giả và làm tăng takeover/lần không cần thiết. | Tuning, τ = ∞: `lane` được chọn (5/5 tới đích, 4,40 takeover/lần). `lane_ttc3` 4/5, 1 timeout, 6,20. `lane_ttc4.5` 4/5, 1 timeout, 7,00. | Sai về guard tốt nhất. Đúng là ngưỡng TTC lớn làm tăng takeover. | Kiểm làn đã đủ để va chạm về 0/5. Thêm TTC 3 s thì một lượt bị kẹt sau xe tải đứng yên và hết giờ. |
| C | Với ngưỡng tuổi 1.5 s, cổng tuổi bắt đầu làm thay đổi kết quả từ độ trễ 1.0 s (khi kế hoạch đang chạy bị quá hạn lúc chờ đề xuất mới), và ở 2.0 s mọi đề xuất đều quá hạn nên thời gian người lái tăng vọt gần toàn bộ lượt. | Cổng tắt và bật cho cùng kết quả ở 0,25 và 0,5 s. Ở 1 s, `takeover_frac` trên eval tăng từ 0,36 lên 0,84. Ở 2 s là 0,96. | Đúng. | Tuổi của kế hoạch khi đề xuất kế tiếp đến xấp xỉ 2 × độ trễ, nên vượt 1,5 s từ độ trễ 1 s (mục 2). |
| E | Sau takeover ép 2 s nhất là lúc đường bận, resume có số reject sau trả quyền và takeover/lần cao hơn replan vì dùng lại kế hoạch cũ đã stale và lạc hậu với xe cắt làn, còn replan hỏi lại hệ 2 nên ổn định hơn dù tốn thêm thời gian chờ. | Eval, lúc bận: `resume` 12,00 takeover/lần và 6,60 reject sau hand-back; `replan` 5,80 và 1,00. | Đúng về takeover và reject. Không đúng hẳn nếu hiểu "ổn định hơn" là an toàn hơn. | Kế hoạch cũ đã quá 1,5 s sau khi người lái giữ 2 s. Trên tuning lúc vắng, `replan` lại có 1 va chạm còn `resume` thì không (mục 3). |

## 1. Độ bất định và thiết kế guard (TN A, B)

Seed tuning. Mỗi ô: tới đích / va chạm (trên 5), takeover/lần. TN A dùng guard mặc định; TN B tắt cổng τ (τ = ∞) và không kiểm tuổi quan sát. Độ trễ 0,5 s, `replan`.

| τ | ∞ (tắt) | 0,6 | 0,4 | 0,2 |
|---|---|---|---|---|
| TN A | 4 / 0, 6,20 | 4 / 0, 6,20 | 4 / 0, 7,20 | 5 / 0, 7,40 |
| `takeover_frac` | 0,27 | 0,27 | 0,32 | 0,42 |
| Đề xuất lỗi được nhận/lượt | 8,80 | 8,80 | 7,60 | 4,40 |

| Guard | none | contract | lane | lane_ttc1.5 | lane_ttc3 | lane_ttc4.5 |
|---|---|---|---|---|---|---|
| TN B | 4 / 1, 0 | 4 / 1, 1,20 | 5 / 0, 4,40 | 5 / 0, 4,60 | 4 / 0, 6,20 | 4 / 0, 7,00 |
| Đề xuất lỗi được nhận/lượt | 15,80 | 13,80 | 8,00 | 8,00 | 8,80 | 8,00 |

- τ được chọn: 0,2. Trên 5 seed eval (guard mặc định): tới đích 5/5, va chạm 0/5, takeover/lần 8,40.
- Guard được chọn: `lane`. Trên 5 seed eval (τ = ∞): tới đích 4/5, va chạm 1/5, takeover/lần 5,00.
- **Guard chọn trên tuning vẫn va chạm trên eval.** `lane` có 0/5 va chạm trên tuning nhưng 1/5 trên eval. Xem log: xe đâm vào xe tải đứng yên khi người lái vừa nhận lại lái 13 bước (0,65 s) ở tốc độ khoảng 21 m/s. Thiết kế `lane` không kiểm TTC nên gọi người quá muộn. Năm seed tuning không có tình huống này nên không cảnh báo được.
- **Các lượt không tới đích** ở τ ≥ 0,4 (guard mặc định) và ở `lane_ttc3`, `lane_ttc4.5` (τ = ∞) trên tuning đều là timeout của cùng một seed: xe dừng hẳn sau xe tải đứng yên và không thoát ra được. An toàn hơn ở đây đổi lấy việc không hoàn thành chuyến đi.

**AUROC của độ bất đồng K mẫu** (`tau.info`, 490 đề xuất, τ = ∞, tuning): chung 0,65, lỗi `unsure` 0,89 (48 đề xuất), lỗi `confident` 0,33 (35 đề xuất). Với `confident`, cả 5 mẫu cùng chọn một đáp án sai nên `u` luôn bằng 0. Đề xuất tốt đôi khi có một phiếu lệch, nên `u` trung bình còn cao hơn; vì vậy AUROC xuống dưới 0,5. Không có ngưỡng τ nào bắt được loại lỗi này.

**Ý nghĩa thật của các mức τ.** Với 5 phiếu và 4 đáp án, `u` của một đề xuất bình thường chỉ nhận các giá trị 0; 0,2; 0,4; 0,6, và cổng dùng dấu `>`. Do đó τ = 0,6 gần như trùng với tắt cổng (chỉ bắt đề xuất hỏng có danh sách mẫu rỗng), τ = 0,4 chỉ bắt `u` = 0,6, và τ = 0,2 bắt từ `u` = 0,4. Trong 48 lỗi `unsure`, 25 có `u` = 0,4 và 12 có `u` = 0,6, nên phần lớn lợi ích chỉ xuất hiện ở τ = 0,2. Cái giá: 46 trong 398 đề xuất không lỗi cũng có `u` ≥ 0,4 và sẽ gọi người oan.

**Guard nào bắt được lỗi `confident`?** Chỉ các guard có kiểm làn, và chỉ một phần. Trong lúc hệ 2 đang lái (τ = ∞, tuning, xem log), `contract` từ chối 0/31 đề xuất `confident`, `lane` 3/21, `lane_ttc3` 4/24, `lane_ttc4.5` 4/21. Guard chặn khi đề xuất trỏ tới làn không tồn tại, làn có xe, hoặc xe trước quá gần. Một đề xuất sai nhưng vẫn khả thi, như đổi làn không cần thiết, thì hợp lệ về hình học nên được nhận.

## 2. Độ trễ và cổng tuổi quan sát (TN C)

τ = 0,4, guard đầy đủ, `replan`. Cổng bật nghĩa là từ chối đề xuất có quan sát cũ hơn 1,5 s. Mỗi ô: tới đích / va chạm / timeout (trên 5), takeover/lần.

| Độ trễ | Tuning, cổng tắt | Tuning, cổng bật | Eval, cổng tắt | Eval, cổng bật |
|---|---|---|---|---|
| 0,25 s | 5 / 0 / 0, 5,80 | 5 / 0 / 0, 5,80 | 5 / 0 / 0, 6,20 | 5 / 0 / 0, 6,20 |
| 0,5 s | 4 / 0 / 1, 7,20 | 4 / 0 / 1, 7,20 | 5 / 0 / 0, 5,20 | 5 / 0 / 0, 5,20 |
| 1 s | 5 / 0 / 0, 4,20 | 5 / 0 / 0, 14,80 | 3 / 2 / 0, 3,20 | 2 / 1 / 2, 15,00 |
| 2 s | 4 / 1 / 0, 1,80 | 5 / 0 / 0, 1,00 | 4 / 1 / 0, 3,00 | 5 / 0 / 0, 1,00 |

**Cổng tuổi bắt đầu đổi kết quả ở độ trễ 1 s.** Ở 0,25 và 0,5 s, cổng tắt và bật cho kết quả giống hệt nhau trên cả hai split, không có lần từ chối `stale` nào. Ở 1 s, takeover/lần tăng từ 4,20 lên 14,80 (tuning) và từ 3,20 lên 15,00 (eval).

**Cái giá khi bật cổng:**

| Độ trễ | Split | `takeover_frac`, tắt → bật | Thời gian tới đích trung bình, tắt → bật |
|---|---|---|---|
| 1 s | tuning | 0,27 → 0,84 | 49,3 → 56,7 s |
| 1 s | eval | 0,36 → 0,84 | 50,5 → 56,7 s |
| 2 s | tuning | 0,18 → 0,96 | 49,5 → 56,9 s |
| 2 s | eval | 0,32 → 0,96 | 54,4 → 56,8 s |

Thời gian chỉ tính trên các lượt tới đích, nên hai cột có thể gồm số lượt khác nhau.

**Cơ chế.** Mỗi lúc chỉ có một yêu cầu đang chờ. Kế hoạch được nhận khi đã có tuổi bằng độ trễ L. Đề xuất kế tiếp dựa trên quan sát ở bước sau đó và cần thêm L giây, nên ngay trước khi được thay, kế hoạch đang chạy có tuổi khoảng 2L.

- L = 0,5 s: tuổi tối đa khoảng 1 s, dưới 1,5 s, cổng không kích hoạt.
- L = 1 s: tuổi lên khoảng 2 s. Kế hoạch chạy được khoảng 0,5 s thì vượt 1,5 s và bị guard từ chối ở bước kiểm lại. Người lái giữ 2 s, chờ đề xuất mới, rồi vòng lặp lặp lại. Vì thế `rejects_after_handback` là 14,00 lần/lượt trên eval.
- L = 2 s: đề xuất đã 2 s tuổi ngay khi đến nên không bao giờ được nhận. Chỉ có 1 takeover nhưng nó kéo dài gần hết lượt. **Takeover/lần thấp ở đây không có nghĩa là ít cần người**; phải đọc cùng `takeover_frac`.

**Cổng tuổi có đáng giá không?** Ở 2 s, va chạm giảm từ 1/5 xuống 0/5 trên cả hai split, nhưng đó là nhờ người lái 96 % số bước. Ở 1 s trên eval, kết quả xấu đi: tới đích 3/5 xuống 2/5, va chạm 2/5 xuống 1/5, thêm 2/5 timeout. Cả hai lượt timeout đều dừng sau xe tải đứng yên. Một cách giải thích là đổi quyền liên tục làm người lái không đủ thời gian đổi làn để vượt, nhưng tôi chưa kiểm chứng riêng điều này. Với L ≥ 1 s, nên giảm độ trễ hoặc gửi yêu cầu gối đầu hơn là chỉ bật cổng.

## 3. Trao quyền và dữ liệu (TN E)

Seed eval. Takeover ép 2 s, τ = 0,4, guard mặc định, độ trễ 0,5 s.

| Lúc ép | `handback` | Tới đích / va chạm / timeout | Takeover/lần | Reject sau hand-back |
|---|---|---|---|---|
| không ép | replan | 5 / 0 / 0 | 5,20 | 1,40 |
| bận | replan | 5 / 0 / 0 | 5,80 | 1,00 |
| bận | resume | 4 / 0 / 1 | 12,00 | 6,60 |
| vắng | replan | 5 / 0 / 0 | 6,00 | 1,20 |
| vắng | resume | 5 / 0 / 0 | 9,40 | 4,60 |

**So `resume` với `replan`.** Trên eval, `resume` cần nhiều takeover/lần hơn ở cả lúc bận (12,00 so với 5,80) và lúc vắng (9,40 so với 6,00), và nhiều reject sau hand-back hơn (6,60 so với 1,00; 4,60 so với 1,20). Đối chứng không ép (`replan`) có 5,20 takeover/lần. Vậy với `replan`, một takeover ép chỉ thêm 0,60–0,80 takeover/lần, gần bằng chính lần ép đó. Với `resume`, nó thêm 4,20–6,80. Lưu ý chế độ hand-back áp dụng cho mọi takeover trong lượt, không chỉ lần ép, nên phần tăng này gồm cả các takeover tự nhiên.

**Vì sao `resume` gây takeover lặp.** Người lái giữ ít nhất 2 s, trong khi guard từ chối quan sát cũ hơn 1,5 s. Nếu trước takeover có kế hoạch đang chạy, nó vì vậy chắc chắn quá hạn khi được chạy lại, và bị từ chối ngay ở bước kế tiếp (0,05 s sau). Xem log trên eval, kiểu takeover lại sau đúng một bước xảy ra 5–7 lần mỗi lượt lúc bận và 3–6 lần lúc vắng. Trên eval lúc bận, `stale` chiếm 5,20 trong 9,80 lần guard gọi người mỗi lượt. `replan` không gặp vì nó chờ đề xuất mới qua được cả hai cổng.

**Vì sao ít takeover hơn chưa có nghĩa là an toàn hơn.** Trên tuning, lúc vắng, `replan` có 6,80 takeover/lần nhưng chỉ 3/5 tới đích với 1 va chạm và 1 timeout, còn `resume` có 12,00 takeover/lần nhưng 4/5 tới đích, 0 va chạm và 1 timeout. Đối chứng không ép trên tuning có 0 va chạm, 1 timeout. Lúc bận thì ngược lại: `resume` có 1/5 va chạm, `replan` 0/5. Va chạm đảo chiều theo điều kiện, nên với 5 seed tôi không kết luận chế độ nào an toàn hơn, chỉ kết luận được về takeover và reject.

**Điểm mù chung.** Cả hai va chạm trên tuning ở TN E đều là xe vượt chạy khoảng 29 m/s đâm từ phía sau khi xe mình ở làn trái với tốc độ 16–21 m/s (xem log). Guard chỉ tính TTC với xe **phía trước**, và chỉ kiểm làn có xe khi đề xuất là đổi làn. Khi đã ở trong làn và đề xuất là `KEEP`, không điều kiện nào nhìn về phía sau. Ba va chạm khi tắt cổng tuổi ở TN C (hai ca ở L = 2 s, một ca ở L = 1 s) cũng có xe từ phía sau như vậy khi hệ 2 đang lái. Cải tiến nên thử đầu tiên là thêm TTC phía sau cho làn đang đi.

**Dữ liệu (`frames.csv`).** Tệp có 974 khung, 416 khung takeover (43 %), 6 đoạn, từ seed tuning đầu tiên, ép lúc bận, `replan`.

- Cách dùng: mỗi khung có `timestamp`, `authority`, `is_takeover`, `segment_id` và `action`. Trong dữ liệu kiểu LeRobot, `authority` là một cột theo khung, `segment_id` cho phép cắt từng đoạn người lái làm mẫu sửa lỗi và tách chúng khỏi khung hệ 2 tự lái. Tệp này chưa có ảnh hay quan sát, nên phải ghép thêm mới huấn luyện được.
- Rủi ro: 43 % số khung là takeover, nhưng một đoạn có thể bắt đầu vì bị ép hoặc vì cổng τ gọi oan, không phải vì hệ 2 sai. Người lái còn giữ tối thiểu 2 s và chờ đề xuất mới, nên nhiều khung chỉ là lái bình thường. Nếu coi mọi khung takeover là "sửa lỗi", mô hình sẽ học lệch về hành vi thận trọng của expert. Bonus D cho thấy nhãn trước takeover cũng nhiễu tương tự.

## 4. Giới hạn

1. **Hệ 2 (ToyVLM tiêm lỗi):** nó đọc giao thông thật rồi chọn lỗi theo xác suất đặt sẵn, với hai loại tách bạch `unsure` và `confident`. AUROC 0,89 của `unsure` là hệ quả của cách tiêm lỗi này. VLM thật có thể sai ở mức tự tin trung gian, nên τ = 0,2 không chuyển sang được.
2. **Người lái (expert script):** phản ứng ngay trong một bước 0,05 s và không mất tập trung. Vì vậy chi phí của 14,80–15,00 takeover/lần ở độ trễ 1 s bị đánh giá thấp; người thật khó nhận lái nhiều lần như vậy. Expert cũng không hoàn hảo: nó kẹt sau xe tải và bị đâm từ phía sau trong vài lượt, nên va chạm đo được là của cả hệ, không riêng hệ 2.
3. **Cảm biến và giao thông kịch bản:** cảm biến là danh sách vật thể có nhiễu, rớt 3 %, không có lỗi nhận diện nặng. Xe khác không phản ứng với xe mình, nên xe vượt từ phía sau không phanh. Số va chạm từ phía sau vì thế có thể cao hơn thực tế, còn kết quả kiểm làn có thể tốt hơn so với camera thật.
4. **Độ trễ đặt sẵn:** L là hằng số 0,25–2 s, không đo trên phần cứng. Ranh giới "cổng tuổi đổi kết quả ở 1 s" phụ thuộc vào L cố định, ngưỡng 1,5 s và việc chỉ có một yêu cầu đang chờ. Nếu độ trễ dao động, một số đề xuất có thể quá hạn cả khi trung bình là 0,5 s.

## 5. Bonus

Tất cả chạy trên seed tuning.

**Giảm tốc thay cho takeover** (`guard --fallback`, τ = ∞). Mỗi ô: tới đích / va chạm / timeout (trên 5).

| Guard | Gọi người | Takeover/lần | Giảm tốc trong làn | Fallback/lần |
|---|---|---|---|---|
| none | 4 / 1 / 0 | 0 | 4 / 1 / 0 | 0 |
| contract | 4 / 1 / 0 | 1,20 | 5 / 0 / 0 | 1,60 |
| lane | 5 / 0 / 0 | 4,40 | 5 / 0 / 0 | 9,40 |
| lane_ttc1.5 | 5 / 0 / 0 | 4,60 | 5 / 0 / 0 | 9,60 |
| lane_ttc3 | 4 / 0 / 1 | 6,20 | 5 / 0 / 0 | 10,40 |
| lane_ttc4.5 | 4 / 0 / 1 | 7,00 | 4 / 0 / 1 | 14,80 |

Với fallback, takeover/lần về 0 ở mọi guard mà số lượt tới đích không giảm. Số fallback cao hơn số takeover vì takeover giữ 2 s và bỏ qua đề xuất trong lúc đó, còn fallback có thể bị kích hoạt lại ở từng đề xuất. Không nên kết luận là không cần người: ở `lane_ttc3`, khe hở nhỏ nhất giảm từ 1,50 m (gọi người) xuống 0,17 m (fallback), tức một lượt suýt va chạm.

**D · cửa sổ nhãn** (τ = 0,4, trung bình 5 seed):

| W (s) | 0,5 | 1 | 2 | 3 |
|---|---|---|---|---|
| Precision | 0,33 | 0,23 | 0,13 | 0,09 |
| Recall | 0,42 | 0,57 | 0,63 | 0,63 |

Tăng W thì recall chững lại ở 0,63 còn precision giảm mạnh. Ở một seed, cả precision lẫn recall bằng 0 với mọi W dù có 143 khung chạy đề xuất lỗi: các lỗi được nhận đều là `confident`, không dẫn tới takeover nào ngay sau đó. Vậy nhãn "W giây trước takeover" nhiễu theo hai chiều: nó gắn cờ khung tốt, vì takeover có thể do đề xuất mới bị từ chối chứ không phải do kế hoạch đang chạy, và bỏ sót lỗi mà bộ giám sát không thấy.

**F · jerk** (τ = 0,4, jerk lớn nhất mỗi lượt, trung bình 5 seed): không blend, 131,4 m/s³ quanh lúc đổi quyền (`n_switch` = 69) so với 15,1 ở phần còn lại. Với `blend_switch` 0,5 s, 16,1 quanh lúc đổi quyền (`n_switch` = 65) so với 17,4 ở phần còn lại. Va chạm 0/5 ở cả hai. Jerk lớn đến từ bước nhảy góc lái khi đổi bộ điều khiển, tới khoảng 0,14 rad trong một bước ở một seed (xem log). Blend trải bước nhảy này ra 10 bước, nhưng cũng làm lệnh của người lái có hiệu lực đầy đủ chậm hơn 0,5 s, điều có thể nguy hiểm khi cần phanh gấp.

## Ghi nhận hỗ trợ

- **Claude Code (Anthropic):** viết code cho TODO 1–10 và ba hàm bonus trong `solution.py`, cài môi trường, chạy các lệnh thí nghiệm, đọc log và soạn bản nháp báo cáo này từ `results.json`.
- **Phần của tôi:** viết bốn dự đoán A, B, C, E trước khi chạy thí nghiệm.
- **Tài liệu:** README, RULES và RUBRIC của nhánh AV.
