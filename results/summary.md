# Deney Sonuçları

Her nokta 4 farklı seed ortalamasıdır, simülasyon süresi 1500 adım.


## A) Ölçeklenebilirlik (sipariş hızı 0.15/adım, batarya farkında enerji)

| Robot | Atama | MAPF | Verim/100 adım | Ort. süre | p95 süre | Çakışma bekl. | Kilitlenme kaçışı | Çarpışma | Plan ms/adım |
|---|---|---|---|---|---|---|---|---|---|
| 4 | greedy | independent | 4.88 | 517.4 | 973.4 | 920 | 76 | 0 | 0.02 |
| 4 | greedy | prioritized | 6.15 | 446.4 | 849.2 | 1 | 0 | 0 | 0.06 |
| 4 | hungarian | independent | 5.37 | 463.3 | 901.3 | 946 | 80 | 0 | 0.02 |
| 4 | hungarian | prioritized | 6.92 | 419.5 | 783.5 | 1 | 1 | 0 | 0.07 |
| 8 | greedy | independent | 7.40 | 396.6 | 740.9 | 3066 | 238 | 0 | 0.05 |
| 8 | greedy | prioritized | 11.68 | 189.7 | 367.7 | 4 | 3 | 0 | 0.16 |
| 8 | hungarian | independent | 8.12 | 368.8 | 674.9 | 3155 | 244 | 0 | 0.04 |
| 8 | hungarian | prioritized | 12.82 | 151.4 | 293.0 | 4 | 1 | 0 | 0.18 |
| 12 | greedy | independent | 6.32 | 448.0 | 861.7 | 7105 | 541 | 0 | 0.07 |
| 12 | greedy | prioritized | 14.75 | 62.3 | 126.0 | 7 | 1 | 0 | 0.28 |
| 12 | hungarian | independent | 6.18 | 354.2 | 838.5 | 6835 | 460 | 0 | 0.06 |
| 12 | hungarian | prioritized | 14.83 | 55.9 | 108.3 | 6 | 1 | 0 | 0.29 |
| 16 | greedy | independent | 5.77 | 354.1 | 840.6 | 10067 | 748 | 0 | 0.10 |
| 16 | greedy | prioritized | 14.82 | 42.4 | 82.8 | 5 | 3 | 0 | 0.41 |
| 16 | hungarian | independent | 5.85 | 329.2 | 753.1 | 10284 | 740 | 0 | 0.08 |
| 16 | hungarian | prioritized | 14.90 | 43.5 | 85.7 | 7 | 4 | 0 | 0.39 |
| 20 | greedy | independent | 4.98 | 386.9 | 929.4 | 14263 | 1151 | 0 | 0.10 |
| 20 | greedy | prioritized | 14.87 | 39.5 | 71.8 | 10 | 2 | 0 | 0.50 |
| 20 | hungarian | independent | 5.20 | 413.1 | 954.2 | 14558 | 1140 | 0 | 0.09 |
| 20 | hungarian | prioritized | 14.92 | 38.0 | 65.0 | 11 | 2 | 0 | 0.49 |

## B) Enerji politikası (hungarian + prioritized)

| Robot | Politika | Tamamlanan | Ort. süre | Batarya biten | Yeniden atama | Şarj olayı | Sipariş başına enerji |
|---|---|---|---|---|---|---|---|
| 8 | aware | 192.2 | 151.4 | 0.2 | 3.0 | 73.5 | 19.69 |
| 8 | naive | 174.0 | 215.8 | 31.8 | 20.0 | 31.8 | 18.30 |
| 12 | aware | 222.5 | 55.9 | 0.0 | 2.5 | 113.0 | 23.20 |
| 12 | naive | 221.8 | 62.9 | 44.5 | 21.8 | 45.8 | 20.09 |
| 16 | aware | 223.5 | 43.5 | 0.8 | 3.0 | 117.2 | 24.82 |
| 16 | naive | 223.8 | 48.4 | 47.0 | 22.0 | 50.5 | 22.44 |

## C) Şarj istasyonu sayısı (14 robot, 0.18 sipariş/adım)

| Şarj ist. | Verim/100 | Ort. süre | Kuyrukta bekleme (robot-adım) | Batarya biten |
|---|---|---|---|---|
| 1 | 6.88 | 215.5 | 10584 | 8.8 |
| 2 | 13.48 | 169.6 | 8678 | 0.0 |
| 3 | 16.80 | 67.8 | 4414 | 0.5 |
| 4 | 17.25 | 44.3 | 1779 | 0.0 |
| 5 | 17.27 | 41.6 | 186 | 0.0 |

## D) Arıza olasılığı (12 robot)

| Arıza olasılığı | Arıza sayısı | Yeniden atama | Verim/100 | Ort. süre |
|---|---|---|---|---|
| 0.0 | 0.0 | 0.0 | 14.87 | 53.2 |
| 0.0005 | 5.8 | 2.8 | 14.82 | 58.0 |
| 0.001 | 12.0 | 9.0 | 14.28 | 71.8 |
| 0.002 | 23.8 | 15.8 | 14.03 | 88.9 |
| 0.004 | 46.0 | 33.8 | 12.28 | 176.1 |
