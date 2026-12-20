# Proje 09 — Warehouse Fleet Scheduling, Multi-Agent Path Finding and Energy Management

**Proje alanı:** Multi-Robot Systems & Optimization  
**Grup ID:** G12  
**Grup üyeleri:** Oğuz Eren, Tunahan Onursal Demiral, Yasin Özay, Onur Ökten ve Esma Cimsit.

## Amaç ve problem tanımı
Yoğun bir depoda birden fazla otonom mobil robotun siparişleri paylaşması ve taşıma görevlerini yürütmesi amaçlanır. Görev dağıtımı, çok robotlu rota planlama, darboğazlar ve batarya yönetimi birlikte ele alınacaktır. Robot gecikmesi veya arızasının diğer robotların görevlerine etkisi de incelenecektir.

## Kapsam ve iş paketleri
1. Depo, robot, sipariş ve enerji modelinin tanımlanması.
2. Görev ataması, çakışmasız hareket ve şarj planlaması için yöntem araştırması ve seçimi.
3. Koordinasyon kararlarıyla çalışan çok robotlu simülasyonun geliştirilmesi.
4. Farklı sipariş yoğunluğu, yerleşim, filo büyüklüğü ve arıza koşullarında deneyler.
5. Bulguların raporlanması ve alternatiflerin karşılaştırılması.

## Yöntemler, algoritmalar ve alternatifler
Araştırma kapsamı: Multi-Agent Path Finding (MAPF), görev atama, job-shop scheduling, mixed-integer linear programming (MILP), sezgisel arama, çok amaçlı optimizasyon ve batarya duyarlı planlama.

Problem **hiyerarşik** olarak çözülür: üstte enerji kuralları, ardından görev atama, en altta çakışmasız yol planlama. Her katman için bir yöntem ve karşılaştırma amaçlı bir alternatif uygulanmıştır:

| Katman | Uygulanan yöntem | Karşılaştırılan alternatif |
| --- | --- | --- |
| Görev atama | **Hungarian (Kuhn-Munkres):** boştaki robotlar × bekleyen siparişler maliyet matrisi üzerinde optimum atama. Atama problemi 0-1 MILP'tir, kısıt matrisi tümüyle unimodüler olduğu için Hungarian bu MILP'in kesin çözümüdür. | **Greedy (FIFO):** en eski sipariş en yakın robota |
| Yol planlama (MAPF) | **Öncelikli Space-Time A\* (WHCA\*):** 16 adımlık pencere, rezervasyon tablosu, vertex ve swap çakışmalarından kaçınma, BFS mesafesi sezgisel fonksiyon | **Bağımsız planlama:** robotlar birbirini yok sayar, çakışmada bekler |
| Enerji | **Batarya farkında:** görevi bitirip şarja dönmeye yetmeyen robota görev verilmez, %30 eşik, en düşük batarya önce şarj, preemption, fırsatçı şarj | **Naive:** %8 eşik, kontrol yok, FIFO şarj kuyruğu |
| Arıza | Arızalanan ya da bataryası biten robotun görevi otomatik yeniden atanır | — |

Her iki planlayıcının altında iki robotun aynı hücreye girmesini ve yer değiştirmesini engelleyen bir güvenlik katmanı vardır; tüm deneylerde çarpışma sayısı 0'dır. Ayrıntılar: [`docs/Proje_Ozeti_ve_Calistirma_Rehberi.pdf`](docs/Proje_Ozeti_ve_Calistirma_Rehberi.pdf)

## Sistem mimarisi ve çalışma akışı
Ayrık zamanlı simülasyonda her adımda: siparişlerin alınması → arıza/onarım → enerji ve şarj kararları → görev atama → rota planlama (4 adımda bir tüm filo, durumu değişen robot hemen) → çakışmasız hareket → enerji tüketimi ve durum geçişleri → metrik kaydı.

Robot durum makinesi:
```
IDLE --atama--> TO_PICKUP --> PICKING --> TO_DROPOFF --> DROPPING --> IDLE
IDLE --batarya düşük--> (şarj kuyruğu) --> TO_CHARGER --> CHARGING --> IDLE
herhangi bir durum --arıza--> FAILED --onarım--> IDLE        (görev yeniden kuyruğa)
hareket halinde --batarya 0--> DEAD --kurtarma--> CHARGING     (görev yeniden kuyruğa)
```

| Modül | Görevi |
| --- | --- |
| `src/sim/warehouse.py` | Depo haritası (28×17: raflar, dar koridorlar, 3 paketleme istasyonu, şarj ve park), BFS mesafe haritaları |
| `src/sim/entities.py` | Robot ve sipariş modelleri |
| `src/sim/allocation.py` | Görev atama (Greedy, Hungarian), enerji fizibilitesi |
| `src/sim/mapf.py` | Space-Time A\*, rezervasyon tablosu, öncelikli/bağımsız planlayıcı, çarpışma güvenlik katmanı |
| `src/sim/simulator.py` | Simülasyon döngüsü, şarj kuyruğu, arızalar, metrikler |
| `src/sim/visualize.py` | Canlı görselleştirme |
| `src/sim/config.py` | Tüm parametreler |

## Araçlar ve simülasyon ortamı
Python 3.10+ ile yazılmış, harici simülatör gerektirmeyen 2B ızgara tabanlı ayrık zamanlı simülasyon. Kütüphaneler: NumPy, SciPy (`linear_sum_assignment`), Matplotlib (görselleştirme), Pillow (GIF).

Varsayımlar: robotlar her adımda 4 komşu hücreden birine geçer ya da bekler (kinematik modellenmedi); siparişler Poisson süreciyle gelir; enerji tüketimi boş hareket %0,35, yüklü hareket %0,55, bekleme %0,03, şarj +%2 / adım (temsilî değerler).

![Simülasyon](simulation/demo.gif)

## Kurulum ve çalıştırma
Tüm komutlar deponun ana klasöründen çalıştırılır.

```bash
pip install -r requirements.txt

python src/tests/test_sim.py                    # doğrulama testleri (~2 sn)
python src/main.py                              # canlı animasyon (10 robot)
python src/main.py --planner independent        # MAPF olmadan: tıkanmayı gözlemleyin
python src/main.py --energy naive               # bataryası yolda biten robotlar
python src/main.py --robots 16 --speed 2        # kalabalık filo, 2x hız
python src/main.py --no-viz                     # animasyonsuz, sadece metrik özeti
python src/experiments.py                       # tüm deneyler (~1 dk) -> results/
python src/main.py --gif simulation/demo.gif    # GIF kaydı
```

Parametreler: `--robots`, `--chargers`, `--rate`, `--allocator {greedy,hungarian}`, `--planner {prioritized,independent}`, `--energy {aware,naive}`, `--fail-prob`, `--steps`, `--seed`. Diğerleri `src/sim/config.py` içindedir. Sabit seed'ler kullanıldığı için sonuçlar tekrarlanabilirdir.

## Testler, deneyler ve sonuçlar
**Testler** (`src/tests/test_sim.py`): hiçbir adımda iki robotun aynı hücrede olmaması ve yer değiştirmemesi, A\*'ın rezerve hücrelerden kaçınması, batarya farkında politikanın batarya bitmesini azaltması, siparişlerin tamamlanması.

**Ölçütler:** verim (sipariş / 100 adım), ortalama ve p95 sipariş tamamlanma süresi, atama bekleme süresi, sipariş başına enerji, şarj olayı ve şarj kuyruğu beklemesi, yolda bataryası biten robot, arıza ve yeniden atama, çakışma beklemesi, kilitlenme kaçışı, çarpışma, adım başına planlama süresi.

**Deneyler** (her nokta 4 seed ortalaması, 1500 adım; tüm tablolar [`results/summary.md`](results/summary.md)):

| Deney | Değişken | Başlıca bulgu |
| --- | --- | --- |
| A — Ölçeklenebilirlik | Robot sayısı 4–20 × atama × MAPF | 12 robotta öncelikli MAPF ile ort. süre ~56 adım, bağımsız planlamada ~354 adım; çakışma beklemesi ~7.000 → ~6. Koordinasyonsuz filo 8 robottan sonra büyüdükçe kötüleşiyor. Hungarian, 8 robotta greedy'ye göre ~%20 daha hızlı. |
| B — Enerji politikası | aware / naive | Yolda bataryası biten robot 31–47 → 0–1, yeniden atama ~22 → ~3. Bedeli: ~2,5 kat şarj, sipariş başına %8–15 daha fazla enerji. |
| C — Şarj altyapısı | 1–5 şarj istasyonu (14 robot) | 1–2 istasyon ciddi darboğaz (verim 6,9 / 13,5), 3'te 16,8; 4'ten sonra kazanç küçük. |
| D — Arızalar | arıza olasılığı 0–0,004 | Arıza 8 katına çıkınca verim ~%17 düşüyor, süre ~3 kat artıyor; yeniden atama sayesinde sistem çalışmaya devam ediyor. |

Planlama süresi 20 robotta bile < 1 ms / adım: bu ölçekte merkezi planlama darboğaz değil; asıl darboğazlar dar koridorlar ve şarj altyapısı.

![Ölçeklenebilirlik](results/A_scalability.png)

**Sınırlamalar:** öncelikli planlama tam/optimal değildir (nadir kilitlenmeler kaçış hamlesiyle çözülür); görev atama anlıktır (gelecek siparişleri hesaba katmaz); kinematik modellenmemiştir; enerji parametreleri temsilîdir.

## Yol haritası
- [ ] Literatür ve alternatif yöntemleri incele.
- [x] Simülasyon ortamını ve performans ölçütlerini seç.
- [x] Depo ve filo modelini kur.
- [x] Görev atama, rota planlama ve enerji yönetimini bütünleştir.
- [x] Deneyleri gerçekleştir ve sonuçları karşılaştır.
- [ ] Teorik raporu ve sunumu hazırla.

## İlerleme günlüğü
| Tarih | Yapılan çalışma | Mevcut durum / sorun | Sonraki adım |
| --- | --- | --- | --- |
| 2026-11-21 | Proje gereksinimleri ve depo iskeleti hazırlandı. | Yöntem ve simülasyon ortamı seçilmedi; CV dosyaları henüz eklenmedi. | CV dosyalarını ekle ve literatür araştırmasına başla. |
| 2026-12-21 | Python simülasyonu (Hungarian/Greedy atama, öncelikli Space-Time A\* MAPF, batarya farkında enerji yönetimi, arıza ve yeniden atama), testler, 4 deney seti ve proje özeti dokümanı eklendi. | Simülasyon ve deneyler tamamlandı. | Teorik rapor ve sunum. |

## Depo düzeni
- `src/`: kaynak kodları
- `simulation/`: simülasyon dosyaları
- `docs/`: raporlar ve diyagramlar
- `results/`: test ve deney çıktıları
- `cv/`: tüm üyelerin CV dosyaları
- `assets/`: görseller ve veri kaynakları
- `references/`: araştırma kaynakları

## Kaynaklar
Dersin proje kataloğu ve GitHub rehberi: [Grup proje kayıt formu](https://docs.google.com/spreadsheets/d/1Lw7YcEnC2zZOtd7IEEs050NBAL25SL06JLMDRPwmgQw/edit). Başlangıç literatür listesi: [`references/kaynaklar.md`](references/kaynaklar.md).

