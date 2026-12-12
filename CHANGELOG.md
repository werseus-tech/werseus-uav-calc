# Değişiklik Günlüğü (Changelog)

Bu projedeki tüm önemli değişiklikler bu dosyada belgelenecektir.
Format [Keep a Changelog](https://keepachangelog.com/tr/1.1.0/) standardına dayanmaktadır.

## [Unreleased]

### Added
- **Revizyon geçmişi**: adlı revizyonlar proje dosyasında saklanır; iki revizyon ya da kayıtlı revizyon ile canlı tasarım yalnız farklı girdi alanları ve sonuçlarıyla karşılaştırılır. Geri yüklemeden önce mevcut tasarım otomatik olarak yeni bir revizyona alınır. JSON okumasından kaynaklanan son basamak ondalık farkları gösterilmez; tamsayı farkları her zaman gösterilir ve kayıtlı proje yuvarlanmaz.
- **Kurtarma kayıtları ve son projeler**: kaydetme hedefinden bağımsız, doğrulanmış anlık kopyalar; son projeler listesi.
- **Yarışma kuralı kaynakları**: her kurala kullanıcının girdiği kaynak ve sürüm bilgisi projede saklanır. Eşik değişince "kontrol edildi" tarihi temizlenir. Eksiksiz bir kaynak uygunluğu belgelemez ve uzak belgeyi doğrulamaz.
- **Tek inceleme**: canlı panel ve tüm rapor biçimleri (JSON, HTML, Markdown) aynı yerelleştirilmiş incelemeyi kullanır.
- **Komut satırı denetimi**: `werseus-uav-calc --check PROJE.json [--lang tr|en] [--report KLASÖR] [--template teknofest|sae|suas]` pencere açmadan gömülü kütüphaneyle hesaplar, uyarıları JSON olarak yazar ve istenirse rapor paketini oluşturur. Hatalı argüman ya da okunamayan dosyada çıkış kodu 2'dir; proje dosyası değiştirilmez.
- **Çevrimdışı BIN/ULG okuma**: ArduPilot DataFlash (`.bin`) ve PX4 ULog (`.ulg`) kayıtları birimleri tahmin edilmeden SI sütunlarıyla okunur.
- **BIN gaz ve motor devri**: ArduPilot DataFlash okuyucusu `CTUN.ThO` sütununu gaz yüzdesine, `ESC.RPM` sütununu motor devrine (rpm) çevirir. ThO birimi değerlerden tahmin edilmez: Copter (`ThH` var) 0–1 kesir, Plane (`NavRoll` var) yüzde olarak okunur; ikisi de yoksa gaz serisi oluşturulmaz, aralık dışı değerler (ör. ters itki) boşluk sayılır. Birden çok ESC kimliği varsa tek seri seçilmez ya da ortalanmaz, devir boş kalır. ULog okuma değişmedi. Fikir ve katkı: tensorust-ai, [PR #1](https://github.com/werseus-tech/werseus-uav-calc/pull/1).
- **Ders 4**: Batarya temelleri (Wh, mAh, C değeri, enerji yoğunluğu, havada kalma süresi), Türkçe ve İngilizce.

- **Bileşen kataloğu** — [KDE Direct](https://www.kdedirect.com/) ürün sayfalarına bağlantılarıyla 13 motor, 7 ESC ve 10 pervane eklendi. ESC akım değerlerine üreticinin belirttiği süre eşlik eder.
- **Simülasyon** — Sakin hava, hafif esinti ve orta esinti önayarları rüzgâr yönünü koruyarak hız ve türbülansı değiştirir. Değerler eğitim amaçlıdır.
- **Küçük ekranlar** — 1024 × 600 ve 1280 × 720 düzenlerinde çalışma alanı için daha fazla yer ayrıldı. Yarışma tabloları yatay kaydırılabiliyor. Revizyon penceresi araç çubukları arasına sığıyor. Durum metni gerektiğinde ikinci satıra geçiyor.
- **Uçuş kayıtları** — PX4 ve ArduPilot projelerinden üç [açık örnekle içe aktarma testleri](docs/accuracy.md#external-flight-log-import) eklendi. Okuyucu, bütünlük denetiminden geçen DataFlash dosyasında son mesaj yarım kalmışsa bu mesajı atlayıp uyarı gösteriyor.
- **Deneysel karşılaştırma** — [UIUC APC 9×4.7SF ölçümleri](docs/accuracy.md#independent-check-on-a-fifth-propeller) ile beşinci pervane örneği eklendi.

### Bilinen sınırlamalar
- Statik testte model, ölçülen itki katsayısını %14,9 ve güç katsayısını %19,3 düşük hesapladı. İleri uçuşta yüksek ilerleme oranında verim farkı büyüyebiliyor. Bu testler tüm hava aracının uçuş sonuçlarını doğrulamıyor.
- Linux derleme ve test adımları Ubuntu 22.04 üzerinde CI iş akışında çalışır.

## [0.0.3] - 2026-11-21

Optimizasyon, üç seviyeli formül açıklamaları, hesaplarla tutarlı uçuş simülatörü, yarışma desteği ve rapor paketi, ölçüm verisiyle kalibrasyon, geri al/yinele ve tasarım karşılaştırma araçları, kimyaya göre batarya modeli, rüzgârlı görev yarıçapı, gerçekçi 3D görünüm, gerçekçi parametrik CAD ve Linux sürümü.

### Added
- **Linux desteği (x86_64)**: Ubuntu 22.04 üzerinde derlenen `tar.gz` paketi (X11 ve Wayland); CI'da Linux işi ve sürüme Linux paketi eklendi. Linux'ta API anahtarları yalnız oturum boyunca bellekte tutulur, diske yazılmaz.
- **Optimizasyon**: görev gereksinimlerinden (uçuş süresi, MTOW, maliyet) kanat açıklığı, narinlik, batarya, motor ve pervane taraması; kütle/süre/maliyet Pareto grafiği, "neden en iyi?" açıklaması ve onayınızla tek tıkla tasarıma uygulama. Pervaneler yalnız standart katalogdan seçilir (sabit kanat ve multirotor ayrı; ölçü ve kanat sayısı; kendi pervanenizi ekleyebilirsiniz; multirotorda hatve de taranır; gövdeye sığanlar).
- **Üç seviyede formül açıklamaları**: her formül Basit (formülsüz günlük dil), Gelişmiş (formül, sembol açıklaması ve sizin değerlerinizle adım adım) ve Uzman (tam formül, varsayımlar, geçerlilik sınırı, kaynak) düzeyinde anlatılır. Formüller ders kitabı gibi dizilir (kesir, kök, üst/alt simge, Yunan harfleri).
- **Üç seviyeli mod ve aşama gruplu gezinme**: Basit / Gelişmiş / Uzman seçimi tek yerden yapılır; sekmeler tasarım aşamalarına göre gruplanır ve kapanabilir. Önkoşulu eksik adımlar gizlenmez, kilitli görünür ve eksik adıma giden bağlantı gösterilir. Optimizasyon, Uçuş simülatöründen önceki isteğe bağlı son adımdır; çalıştırmadan "İleri" ile geçilebilir.
- **Hesap doğrulama**: ortak fizik çekirdeği için kopya önleyici test, referans uçak doğrulama paketi ve doğruluk payları belgesi (`docs/accuracy.md`).
- **Yarışma desteği** (Gelişmiş seviyede "Yarışma" sekmesi): TEKNOFEST (sabit kanat, döner kanat) ve SAE Aero (Regular, Micro, Advanced) örnek şablonları. Kural değerleri yalnızca örnektir ve her yıl değişir; sınırları o yılın resmî şartnamesiyle doğrulayın. Sınırlar düzenlenebilir, kurallar açılıp kapatılabilir, kendi kuralınızı ekleyebilirsiniz. Kural kontrolü (geçti / kaldı / uygulanmaz / bilinmiyor, pay ile); mevcut tasarımı kayıtlı bir proje dosyasıyla yan yana karşılaştırma. XFLR5 uçak XML'i ve `.dat` profil dosyası (Selig ve Lednicer) içe/dışa aktarma, AVL geometri dışa aktarma.
- **Yarışma teknik rapor paketi (taslak)**: Dışa aktar veya Proje menüsünden tek tıkla TEKNOFEST tarzı, SAE Aero Design tarzı ya da AUVSI SUAS tarzı rapor taslağı. Klasörde tek dosyalık `report.html` (yazdırmaya uygun), `report.md` ve SVG grafikler (sürükleme poları, kısıt diyagramı, kütle dağılımı, statik itki), `report.json` ve tam tasarım raporu bulunur. Her bölümde "ne yazılmalı" yönlendirmesi, kural kontrolü tablosu, malzeme listesi ve formül eki vardır. Belgeler resmî biçim değildir; kural değerleri örnektir. Aynı adla yeniden dışa aktarınca önceki paket silinmez, yeni klasör `_2`, `_3` … adıyla açılır.
- **Geri al / Yinele**: Ctrl+Z, Ctrl+Y (veya Ctrl+Shift+Z) ve Proje menüsünde Geri al / Yinele. Bir kaydırıcıyı sürüklemek ya da bir kutuya hızlıca yazmak tek adım sayılır; en çok 64 adım. Yeni proje, proje açma ve örnek yükleme geçmişi temizler.
- **Referans tasarım ve varyantlar**: alttaki özet şeridinde "Sabitle" ile mevcut tasarımı referans alın; her temel değerin yanında renkli fark gösterilir (yeşil daha iyi, kırmızı daha kötü; maliyet farkı dahil). Gelişmiş ve Uzman seviyede en çok 8 adlı varyant saklanabilir, yüklenebilir, referans yapılabilir veya silinebilir. Varyantı olmayan proje dosyaları eskisiyle aynı yazılır.
- **Duyarlılık (tornado) grafiği** (Gelişmiş/Uzman): "Ne en çok etkiler?" penceresi her girdiyi tek tek ±%10 değiştirir (batarya, faydalı yük, kütleler, açıklık, kanat alanı, CD0, pervane, verim vb.) ve uçuş süresi, askı süresi, tutunma kaybı hızı veya menzil üzerindeki etkiyi en etkiliden başlayarak sıralar. Yalnız "Hesapla" düğmesiyle çalışır; tasarım değişince sonucun eskidiği yazılır.
- **Görevden başla** (isteğe bağlı): yeni projede tür seçim penceresinin üstünde görev (haritalama, FPV/yarış, yük taşıma, uzun süre, yarışma), faydalı yük, süre, menzil ve pistsiz kalkış sorulur; uygun tür ve örnek şablon gerekçesiyle önerilir. Atlanabilir; mevcut projeleri etkilemez.
- **Tasarım sağlık karnesi**: sağ paneldeki Canlı analiz bölümünün başında, her seviyede altı satır: kütle payı (seçili yarışma şablonunun MTOW kuralına göre), itki/ağırlık, statik marj veya ağırlık merkezi kaçıklığı, batarya akımı, yapı payı ve gereksinime göre uçuş süresi. Bir satıra tıklayınca ilgili adım açılır. Yalnız mevcut kontrolleri ve eşikleri kullanır.
- **Rüzgârlı görev yarıçapı**: Uçuş süresi ve Multirotor sekmelerinde rüzgâr hızı ve yönü girişi; gidiş-dönüş yarıçapı durgun havada (menzilin yarısı), girilen rüzgârda, rota boyunca rüzgârda (en kötü yön) ve yan rüzgârda gösterilir (rüzgâr üçgeni). Sabit kanatta rüzgârda en iyi yarıçap ve onu veren hava hızı da gösterilir. Rüzgâr hava hızına eşit ya da büyükse "Dönülemez" yazılır. Rüzgâr 0 iken sonuç eski menzilin yarısıyla aynıdır; eski projeler rüzgârsız açılır.
- **UIUC pervane doğrulaması**: pervane modeli UIUC Propeller Data Site rüzgâr tüneli verileriyle (APC 10x4.7SF, 10x7E, 9x6E, 11x4.7SF) karşılaştırılır; bulunan sapmalar (statik CT %5–19 düşük, yüksek ilerleme oranında itki eksik) `docs/accuracy.md` içinde açıkça belirtildi.
- **Kontrol yüzeyleri ve kontrol etkinliği**: projede kanatçık, flap, irtifa/istikamet dümeni, elevon ve V-kuyruk dümeni tanımı tek yerde tutulur ve hesaplar, simülatör, 2D şema, 3D görünüm ve CAD aynı tanımı kullanır. AVL dışa aktarımı bu yüzeylerden `CONTROL` blokları yazar. Kontrol ayarı sekmesi tam kanatçıkta yatış sarmal açısını (pb/2V), seyirde yatış hızını ve irtifa dümeni kontrol gücünü (Cm_δe) gösterir. Simülatörde yatış, yunuslama ve sapma etkinliği yüzeylerin boyutuna göre ölçeklenir (varsayılan yüzeylerde sonuç değişmez). 2D şemada kontrol yüzeyleri ve küçük bir açıklama çizilir.
- **Gerçekçi 3D görünüm**: konturlu gövde ve kanopi, kanat-gövde birleşim yuvarlatması, bükümlü pervane palaları ve kapak (spinner), motorlar, multirotor gövde/kol/kızak ayrıntıları; malzemeye göre gölgelendirme (kompozit, karbon dokuma, kanopi camı, eloksal alüminyum, plastik/kauçuk). 3D görünümde açılıp kapanan **teşhis katmanı**: itki okları, pervane ucu açıklık halkaları ve uyarı rozetleri, ağırlık merkezi–nötr nokta (statik marj) koridoru ve açıklaması.
- **Gerçekçi parametrik CAD** (FreeCAD ve build123d): 8 istasyonlu konturlu gövde loftu, üst güvertede aviyonik kapağı, kanatta dihedral ve burulma, kanatçık/flap/elevon/dümenler ayrı parça olarak (menteşe pahı, uçlarda boşluk, ebeveyn yüzeyde mikro servo yuvası ve kablo kanalı), multirotorda alt ve üst plaka, dikmeler, 30,5×30,5 ve 20×20 mm uçuş kontrolcüsü delikleri ve 16/19/25 mm motor delik desenleri. FreeCAD'de ölçüler Spreadsheet'e bağlı kalır. Ölçülerin kaynakları ve proje varsayılanları `docs/cad_references.md` içinde.
- Simülatörde motor sargı sıcaklığı: her motorun sargısı yüke göre birinci dereceden gecikmeyle ısınır (zaman sabiti 120 s, varsayım), direnç bakırın 0,00393/K katsayısıyla değişir. Simülatör telemetrisine en sıcak sargı sıcaklığı eklendi.
- Güç sistemi sekmesinde kullanılabilir şarjın sonundaki (1 − DoD) motor gerilimi satırı.
- Örnekler menüsüne Hexa 550 örneği eklendi.
- Alttaki özet şeridinde uçuş süresi için açıklama: sabit kanatta en uzun süre hızındaki değer gösterilir, ipucunda seyir hızındaki süre de yazar; multirotorda askıda uçuş süresidir.
- **Uçuş kaydı oynatma (3D simülatör)**: Uçuş kaydı sekmesiyle aynı CSV okuyucusuyla yüklenen bir kayıtta araç, fizik yerine kaydedilen konum ve duruşla hareket eder; oynat/duraklat, 0,5×–4× hız, zaman kaydırıcısı, 3D görünümde kayıtlı yol çizgisi (dağların arkası gizlenir) ve göstergede kayıt ile model değerleri yan yana. "Model" sütunu kayıt boyunca ayrı bir fizik koşusu değildir; tasarımın o hava yoğunluğundaki sabit seyir/askı değerlerini gösterir. GPS ya da duruş sütunu olmayan kayıtlar için açıklama, yol çıkarılamayan kayıtlar için hata mesajı.
- **Ölçüm verisiyle kalibrasyon** (Uzman seviyede İtki standı ve Uçuş kaydı sekmeleri): itki standı verisinden CT, itki, motor verimi ve motor başına bekleme akımı; uçuş kaydının kararlı askı/seyir bölümlerinden toplam güç, CD0 (sabit kanat) ve pil kapasitesi katsayıları önerilir. Uyum kalitesi (R², nokta/bölüm hata tabloları), önce/sonra tahmin karşılaştırması, zayıf uyum ve sınırlanan katsayı uyarıları. Düzeltmeler yalnız onay penceresinde onaylarsanız uygulanır ve sıfırlanabilir; uygulanmamış katsayılar hiçbir sonucu değiştirmez.
- **V-n uçuş zarfı ve açıklık yük dağılımı** (Yapı sekmesi): pozitif/negatif tutunma kaybı sınırları, limit ve nihai yük kutusu, ±7,5 m/s sağanak doğruları; 21 istasyonlu Schrenk yaklaşımıyla açıklık boyunca taşıma L'(y) ve eğilme momenti M(y). 3D teşhis katmanına "Taşıma ve kiriş yükü" şeridi eklendi.
- **Dihedral ve kanat burulması proje alanı oldu** (Geometri sekmesi): 3D görünüme ve FreeCAD/build123d çıktısına aktarılır; eski projeler önceki sabit varsayılanlarla açılır.
- **Görev profili zaman çizelgesi** (Görev enerjisi): irtifa, pil uç gerilimi, akım ve motor sargı sıcaklığı aynı zaman ekseninde; fareyle gezilerek okunur.
- **3D stüdyo görünümü**: Stüdyo, Dış mekan ve Teknik ışık modları; beş boya deseni; kontrol yüzeylerini ve pervaneleri hareket ettiren "Canlandır", otomatik "Döndür" ve kanat akış çizgileri, kanat ucu girdapları, rotor aşağı akımını gösteren "Akış" görünümü. Multirotorda pil, GPS direği, FPV kamera ve seyrüsefer ışıkları; sabit kanat/VTOL'da gimbal tareti, pitot ve kanat ucu ışıkları.
- **"Ne olursa?" şeridi**: 3D görünümün altında açılıp kapanan tek satır; gövde/açıklık, dihedral, faydalı yük, pil, pervane ve rüzgârı sürükleyip modeli ve sonuçları anında görme.
- **Simülatörde gimbal kamera ve otopilot**: burun altı birinci şahıs kamera (fareyle yön, tekerlekle yakınlaştırma); sabit kanatta 45 m'de sekiz çizen, multirotorda 22 m'de devriye atan otopilot (elle kumanda devreden çıkarır).
- **Hızlı CAD (build123d) arka ucunda örneklemeli çakışma denetimi** ve montajın tek dosya `Montaj.stl` çıktısı.
- Yenilenen açık ve koyu tema: kartlar, segmentli düğmeler, uyarı bantları, sağlık karnesi, tür kartları ve simülatör göstergesi.
- **Rüzgâr görünümü**: 3D görünümde rüzgârla akan çizgiler ve rüzgâr tulumu (arazinin arkasında kalanlar gizlenir); göstergede yön, hız ve hamle uyarısı.

### Changed
- **Daha sade arayüz:** Basit / Gelişmiş / Uzman seçimi tek açılır menü; 3D görünümün iki satırlık düğmeleri tek satıra indi (görünür: görünüm türü ve Sığdır; kamera, katmanlar, görünüş, ışık ve kaplama "Görünüm" menüsünde; canlandırma, döndürme, Ne Olursa? ve görünümü gizle "…" menüsünde). Tasarım adımları merkezdeki başlıkta tek blok: tıklanınca tüm adımlar listelenir. Sol panel yalnız adımın girdilerini tam yükseklikte gösterir ("Girdiler" düğmesiyle gizlenir; kapalıyken girdiler 3D görünümün altına geçer), 3D görünüm merkezin tamamını kullanır; "Bu adım hakkında" açıklaması kapalı başlar. Kanat ve kuyruk profili kart galerisi yerine açılır listelerden seçilir (her satırda kullanım ve tahmini CL_max; kendi .dat dosyası katlanır bölümde). Sağ analiz paneli "Analiz" düğmesiyle kayarak açılıp kapanır. İniş takımında tekerlek kaportası kaldırıldı, tekerlekler gövdeye göre küçültüldü.
- **Batarya gerilimi artık hücre kimyasının açık devre gerilimi (OCV) eğrisini izler** (LiPo, LiHV, Li-ion NMC, LiFePO4): `V = OCV(SoC) − I·R0`. Uçuş süreleri, eğri üzerinde sabit güçle boşalma ve paket iç direnci kaybıyla hesaplanır. Bu tek kaynak hesaplar, itki eğrileri, görev enerjisi, güç sistemi, uçuş kaydı pil kapasitesi tahmini ve simülatör tarafından kullanılır (simülatördeki doğrusal 0,88–1,14 × anma modeli kaldırıldı). **Sonuçlar değişir**: örnek projelerde (Li-ion P42A) uçuş süreleri %4–7 artar (ör. quad_250_x askı 20,62 → 21,49 dk, fixed_wing_2kg_1600mm seyir 80,49 → 85,14 dk); ayrıntılar ve kaynaklar `docs/accuracy.md` içinde. Eğriler tek bir hücrenin ölçümü değil, temsilî ders kitabı eğrileridir.
- Güç sistemi sekmesi artık hesaplarla aynı paket iç direncini kullanır (önceden kimyaya göre ayrı bir kestirim vardı).
- Excel dışa aktarımında uçuş süresi formülüne batarya teslim katsayısı (`k_bat`) eklendi.
- Simülatör–hesap uçuş süresi karşılaştırması artık tüm boşalma boyunca ölçülür; fark %0,5'in altında, test payı %10'dan %3'e indirildi.
- **Uçuş simülatörü hesaplarla tutarlı**: motor, ESC, pervane ve pil artık itki eğrileri sekmesindeki (ve optimizasyondaki) modelle çalışır; itki, devir ve güç irtifaya ve hava sıcaklığına göre değişir. Pist yüksekliği ve ISA sıcaklık farkı (sıcak/soğuk gün) ayarı; göstergede basınç, sıcaklık, yoğunluk ve yoğunluk irtifası. Simülatörde hesapla karşılaştırma tablosu (tutunma kaybı hızı, kalkış koşusu, tırmanma, süzülme, dönüş, seyir/askı gücü, uçuş süresi, statik itki) ve bunları örnek projelerde sınayan otomatik testler. Kalkış koşusu ve kalkış hızı bu nedenle daha gerçekçi (kalkış ~1,16 × tutunma kaybı hızında).
- **Simülatörde ölçüm kalibrasyonu**: uygulanan kalibrasyon katsayıları (CT, itki, FM, motor verimi, CD0, pil kapasitesi, bekleme akımı) simülatörde de hesaplardaki gibi kullanılır; uçuş kaydından gelen toplam güç katsayısı simülatöre uygulanmaz (simülatör fiziksel modeldir).
- Üst çubuktaki Uzman düğmesi ve ayrı öğretmen seviye seçimi, tek bir üç seviyeli seçimle birleştirildi; formül ve ders açıklamaları da bu seviyeyi izler. Eski projeler açılırken seviye kayıtlı ayarlardan otomatik belirlenir, sonuçlar değişmez.
- Temel değerler (MTOW, uçuş süresi, tutunma kaybı hızı veya askı gazı, statik marj veya T/W, uyarı durumu) artık alttaki özet şeridinde tek yerde gösterilir; ayrıntılar Özet sekmesinde kalır.
- Aynı fizik formülleri (devir, indüklenmiş hız, hava yoğunluğu, kablo kesiti) tek ortak modülde toplandı.
- "En iyileyici" adı "Optimizasyon" oldu.
- **Rüzgâr tüneli**: canlı tünelin panel yöntemiyle karşılaştırması (eğilim aynı, kaldırma eğimi düşük, sürükleme yüksek) ekranda ve testte belirtildi.
- Program boşta daha az işlemci kullanır: proje her karede yeniden metne çevrilmez, yalnız değişiklik olduğunda (büyük projelerde boş karede yaklaşık 6–7 kat daha az iş).
- CAD çıktısı iptal edildiğinde ya da program kapanırken FreeCAD/Python süreç ağacının tamamı güvenilir şekilde kapatılır.
- CAD çakışma denetimi kanat yuvası çevresinde daha sık örnekleme yapar; önceden kaçan küçük çakışmalar (ör. kanadın yuva tabanına 0,5 mm girmesi) artık bulunur.
- Kalibrasyon sonrası sabit kanatta tepe akım, C oranı, motor gücü önerisi ve akım/kurulu güç kontrolleri de kalibre edilmiş güçle yeniden hesaplanır.

### Fixed
- Pervane eğrilerinde sıfır ilerleme katsayısı (cp0) adımı yok sayılıyor, pervane verimi %100'ü aşabiliyordu.
- Optimizasyon: en küçük pervanenin hep kazanması, zayıf itki/ağırlık sınırları, geçersiz aralıkta NaN, sekmeler arası uçuş süresi farkı (Uçuş süresi sekmesi iki değer ve açıklama gösterir).
- Formül gösteriminde eksi sıfır, Yunan harflerinin italik dizimi ve iç içe parantez sınırı.
- Linux'ta derlemeyi bozan Windows'a özgü kimlik bilgisi ve CAD çalıştırıcı kodları.
- Dağ ortamında havadan başlangıçta uçak birkaç saniyede araziye çarpıyordu; başlangıç yüksekliği ilk uçuş yolundaki araziye göre seçilir. Kamera araziye girmez; ortam değiştirince uçuş (ve kaza durumu) sıfırlanır.
- Tasarım noktasında hız alanına girilen değer bir sonraki karede hazır değere geri dönüyordu.
- "İleri" düğmesi adımları atlıyordu (1 → 3 → 5); artık soldaki listeyi sırayla izler.
- Geometri sekmesinde `.dat` profil yükleme hataları artık gösteriliyor.
- Kalibrasyon kayıtlarındaki tarih bazı günlerde yanlış hesaplanıyordu (ör. artık yıl 29 Şubat).
- Multirotorda Ağırlık ve Stabilite sekmeleri sabit kanat ekranlarını açıyordu ve görünmeyen sabit kanat alanları yüzünden adımlar kilitlenebiliyordu; Basit modda Multirotor sekmesinde soru yoktu. VTOL'da rotor kolu girdisine hiçbir sekmeden ulaşılamıyordu; artık Yapı sekmesinde kanat kirişiyle birlikte gösterilir.
- Bileşen veritabanı güncelleme adresi yanlış dalı gösteriyordu.
- Linux/macOS: hata raporlarında ev klasörü ve bilgisayar adı artık gizlenir; programı kaldır seçeneği program dosyasını da siler (klasörü yalnız boşsa); Windows Kimlik Bilgisi Yöneticisi seçeneği yalnız Windows'ta gösterilir.
- Program çökerse hata raporu hiçbir durumda gizlenmemiş kişisel bilgiyle diske yazılmaz.
- Multirotor CAD'inde motor yuvasının cıvata delikleri koldaki deliklerle 45° kaçıktı; yuva artık kolun deliklerine oturur.
- Sihirbazda yalnız önceki adıma bakmak, tamamlanmış sonraki adımları "güncelleme gerekli" yapıyordu.
- Basit modda menüden geri al / yinele, yinele geçmişini silebiliyordu.
- Sabitlenmiş referans tasarım, yeni proje, dosya açma ve örnek yüklemede temizlenmiyordu.
- Duyarlılık (tornado) grafiği kütüphane ve genel şablon pillerinde iç direnci değiştiriyordu; VTOL'da askı verimi (FM) çubuğu yoktu.
- Genel şablon pillerinde şablonun iç direnci kullanılmıyordu.
- Sabit kanatta rüzgârlı en iyi görev yarıçapı uçuş kalibrasyonunu yok sayıyordu; ısıl hesap kalibre seyir gücünü görmüyordu.
- "Görevden başla" multirotorda faydalı yük satırının kütlesini güncellemiyordu (MTOW ile ağırlık merkezi farklı kütle kullanıyordu).
- Rapor paketi grafiklerine geçersiz geometride "NaN" yazılabiliyordu.
- Linux/macOS'ta CAD iptali yardımcı alt süreçleri de kapatır.
- "Bana batarya öner" en hafif paketi seçtiği için batarya payı kırmızıya (ör. %9) düşebiliyordu; artık payı yeşil banda (%25-45) yakın paket seçilir ve batarya denge payını veren konuma yerleştirilir. Basit modda görünmeyen "Bataryayı en uygun yere koy" düğmesi batarya bölümüne de eklendi.
- "Sabit iniş takımı" seçimi yalnız sürüklemeye ekleniyor, 3D görünümde tekerlek çizilmiyordu; artık sabit kanat, uçan kanat ve VTOL'da görünür.
- Burun altındaki kamera gimbali 3D görünümde her zaman çiziliyordu; artık yalnız "Kamera gimbali" seçiliyken görünür.
- Simülatör: ağırlık merkezi öne alınmış uçan kanat pistte başlatılınca burnunun üstüne devriliyordu; ağırlık merkezi geride olan klasik kanat ise kuyruğuna oturuyordu. Tekerlekler artık ağırlık merkezine ve ayak boyuna göre yerleşiyor, tüm kanatlı tipler pistte düz duruyor.
- Simülatör: tutunma kaybından sonra uçak, kumandalar ortadayken de sürekli yuvarlanan bir dönüşe kilitlenip yere kadar düşebiliyordu; artık burnu düşüp birkaç saniyede toparlanıyor.
- Simülatör: pistin orta şeridi ve beyaz çizgileri uzakta asfaltla titreşip kayıyordu; katmanlar ayrıştırıldı.
- Excel dışa aktarımında tarih formülü bozuktu (her yıl şubat sonunda yanlış tarih, hata ayıklama derlemesinde çökme); tarih hesabı tek ortak fonksiyonda toplandı. Hata raporundaki zaman damgası da artık gerçek tarih yazıyor.
- "Ne Olursa?" şeridi dihedral'i 0° gösteriyordu (3D ve CAD tipin varsayılanını çiziyordu); artık aynı değeri ve [-15°, 15°] aralığını kullanıyor.
- İngilizce metinlerde yüzde işareti sayının önündeydi ("%3"); "3%" biçimine çevrildi.
- Hakkında penceresindeki GitHub adresi tıklanabilir bağlantı oldu.
- build123d çakışma yoklaması sınırda kalan noktaları da çözüyor.
- Geliştirme: tüm metin dosyaları LF satır sonuyla tutuluyor; hata ayıklama derlemeleri daha küçük ve testler daha hızlı.
- Simülatörde dengeli modda tam geri + tam yana levye, uçağı tutunmaya ve sürekli taklaya sokabiliyordu: hücum açısı koruması, dönüşte doğru yatış hızı hesabı, uçan kanatta elevonlarda yatışa öncelik ve dümensiz gövdelerde daha dar yatış/yunuslama sınırı eklendi.

### Bilinen sınırlar
- Batarya OCV eğrileri tek bir hücrenin ölçümü değil, temsilî ders kitabı eğrileridir; LiHV için yayımlanmış tablo kullanılmadı, LiPo eğrisi 4,35 V'a uzatıldı (varsayım). Yüksek akımda teslim edilen enerji birkaç % iyimser olabilir.
- Pervane modeli yüksek ilerleme oranında (J ≈ hatve/çap ve üstü) itkiyi ve verimi ölçümden düşük verir (UIUC karşılaştırmasında bilinen açık).
- Konturlu gövde katısında geniş geometrik toleranslar kalıyor; dışa aktarılan FCStd/STEP gövdesi başka CAD araçlarındaki boolean işlemlerinde sorun çıkarabilir. Çakışma denetimi (iki arka uçta da örneklemeli) bundan etkilenmez; yalnız bazı çakışmaların hacmi raporda 0 mm³ görünebilir.
- 3D önizleme kanat başına tek kontrol yüzeyi çizer: kanatçık varken flap gösterilmez, tek taraflı yüzey iki yana aynalanır. CAD çıktısında ikisi de doğrudur.
- Multirotor CAD çerçevesi örnek projelerde LW-PLA malzemesiyle hesaplandığı için programın çerçeve kütlesi tahmininin yaklaşık 0,42 katı çıkar; bu yüzden quad örneklerinde CAD kütlesini tasarıma aktarma kapalıdır.

## [0.0.2] - 2026-11-18

Tasarımdan teste uzanan analiz ekranları, uçuş simülatörü ve canlı rüzgâr tüneli.

### Added
- **Uçuş simülatörü**: sabit kanat, multirotor ve VTOL için 6 serbestlik dereceli fizik (RK4, 400 Hz), trim çözücü, motor arızasına dayanıklı rotor dağıtımı; takip kamerası, gösterge ekranı ve senaryolar. Basit modda da açılır. Açık arazi, pist, şehir ve dağ ortamları; arazi ve bina çarpışması; tekerlekli pist kalkışı (yuvarlanma sürtünmesi, fren, burun tekeri); hareket eden kumanda yüzeyleri, dönen pervaneler ve canlı dümen sapma paneli.
- **Canlı rüzgâr tüneli**: uçak kesitleri etrafında D2Q9 lattice-Boltzmann akış çözücüsü, duman ve basınç görünümleri; arka planda çalışır.
- **Aerodinamik ve itki**: pervane–gövde etkileşimi (downwash), sınır işaretli itki eğrileri ve uçuş modu tablosu, rüzgâr/sağanaklı görev enerji bütçesi, ısıl ve güç dağıtımı analizi.
- **Denge ve kontrol**: kütle özellikleri (ağırlık merkezi, atalet tensörü, itki merkezi kayması); kontrol ayarı (PID/filtre önerileri, uçuş yazılımına aktarma, motor kaybı kontrol edilebilirlik matrisi).
- **Yapı**: kiriş sonlu elemanlar ile dayanım ve titreşim analizi; düz parçalar için 2D topoloji optimizasyonu.
- **Sistemler**: kablo demeti ve uçuş kontrolcüsü pin planı, RF bağlantı bütçesi/anten yerleşimi/EMI kontrolü, sensör görüş alanı ve titreşim sönümleme, görev bilgisayarı yükü, pervane gürültüsü, radar kesit alanı/IR izi/GNSS kaybı kayması, güvenilirlik (MTBF).
- **Doğrulama**: itki standı verisi içe aktarma ve SITL/HIL parametre çıktısı, uçuş kaydı ile tasarım karşılaştırması, sürü düzeni ve ağ kontrolü.
- **Mevzuat**: EASA, FAA ve SHGM sınıf kontrolü ve kural tablosu.
- **Çıktılar**: maliyetli malzeme listesi ve DXF levha yerleşimi; FreeCAD'in yanında hızlı build123d CAD yolu (STEP, STL, DXF).
- **Bileşen kütüphanesi**: mekanik standartlar ve bileşen kayıtları; görüntüleme, düzenleme, içe/dışa aktarma ve bataryayı tasarıma uygulama.
- **Tasarım yardımcıları**: profil seçilen her yerde 2D kanat profili çizimi (kalınlık ve kamber değerleriyle); VTOL için kuyruk tipi seçimi.

### Changed
- Uzman moddaki sekmeler tasarım sırasına göre dizildi: gereksinimler, geometri ve ağırlık, aerodinamik, itki ve enerji, denge ve kontrol, yapı, sistemler, doğrulama, çıktılar.
- 3D görünüm: profilli kanat yüzeyleri, yapı ağları ve ışıklandırma.

### Fixed
- VTOL'da itici motor ve pervanenin kuyruk yüzeylerine çakışması giderildi; açıklık sağlanamazsa uyarı gösterilir.

## [0.0.1] - 2026-11-11

İlk herkese açık sürüm (Windows x64, Türkçe ve İngilizce).

### Added
- **Platform türleri**: konvansiyonel sabit kanat, V-kuyruk, uçan kanat, multirotor (3/4/6/8 kol; X, +, H, koaksiyel) ve VTOL quadplane.
- **Adım adım sihirbaz ve Uzman Modu**: sıralı, doğrulamalı tasarım adımları; tüm adımlar geçerli olunca serbest sekme gezintisi. Yeni başlayanlar için "Basit" mod (tüm adımlarda ve tüm drone türlerinde) ve "Neden bu sonuç?" açıklamaları.
- **Yeni arayüz**: üç panelli düzen (girdiler solda, canlı analiz sonuçları sağda, görünüm/grafik/formüller ortada), açık ve koyu tema, drone türü seçim kartları.
- **CAD tarzı 3D görünüm**: yörünge kamerası, perspektif/ortografik izdüşüm, İzometrik/Üst/Ön/Yan hazır görünümler; 3D başlatılamazsa 2D şemaya otomatik dönüş. Ölçekli 2D teknik çizim (CG/NP göstergeli) de var.
- **Tam Ayarlar sayfası**: dil, tema, 3D ızgara ve kamera varsayılanı, arayüz ölçeği, yapay zekâ, FreeCAD yolu ve süre sınırları, veri ve gizlilik, veritabanı, Hakkında.
- **Öğretmen modu**: öğrenci seviyesi seçimi, adım derslerinde "Bana öğret", etkileşimli mini testler, "Neden bu sonuç çıktı?" açıklamaları ve sınıf raporu.
- **İsteğe bağlı yapay zekâ yardımcısı**: yerel Ollama modelleri ile OpenAI uyumlu, Anthropic ve Gemini bulut sağlayıcıları. Varsayılan olarak kapalıdır; öneriler yalnız onayınızla uygulanır, sınır denetiminden geçer ve geri alınabilir. API anahtarları Windows Kimlik Bilgisi Yöneticisi'nde saklanır.
- **Rüzgâr tüneli (ön tasarım düzeyi)**: 2D profil için panel yöntemi ve sınır tabaka, 3D kanat için girdap kafesi yöntemi (VLM); Cp dağılımı, kutup eğrileri, açıklık boyunca dağılım ve "programın formülleri ile tünel" karşılaştırması. Proje değerlerini değiştirmez; arka planda çalışır ve iptal edilebilir.
- **FreeCAD parça ve montaj çıktıları** (FreeCAD 1.1, isteğe bağlı): drone türüne göre parça seti için parametrik `.FCStd` ve `.STEP` dosyaları, bağlantı noktalarına göre yerleşimli montaj dosyası, malzeme listesi (`BOM.md`, `BOM.csv`) ve montaj raporu. Çakışma/temas kontrolü, bağlantısız parça uyarısı ve CAD kütlesini onayınızla tasarıma aktarma. NACA profil önizlemesi.
- **Excel dışa aktarma**: girdiler, hesaplar ve özet sayfalarıyla, formüllü `.xlsx` hesap tablosu (TR/EN).
- **Topluluk bileşen veritabanı**: hücre, batarya paketi, motor, pervane ve ESC verileri programın içinde gelir; güncelleme yalnız onayınızla, SHA-256 ve şema doğrulamasıyla yapılır.
- **Genel ve özel bataryalar**: hücre sayısı, kapasite, Wh/kg ve sürekli/pik akıma göre şablonlar ve kullanıcı tanımlı batarya girişi. Multirotor için gövde/kol yapı adımı; boru seçiminde sehim kriteri.
- **Multirotor hesap çekirdeği**: Leishman momentum teorisiyle askı gücü (ideal ve elektriksel), disk yükü, komşu pervane açıklığı, ağırlık merkezi analizi.
- **Dil ve raporlama**: tam Türkçe/İngilizce arayüz (otomatik dil algılama, anlık değiştirme), Markdown tasarım raporu, 6 hazır örnek proje (`examples/`).
- **Güvenlik ve bakım**: çökme günlüğü (`%APPDATA%\WerSeuS\logs\`), yol/anahtar maskelemeli, kullanıcı onaylı hata bildirimi (e-posta veya GitHub Issue), tek tuşla program kaldırma (`--uninstall`). Ekran okuyucu desteği (accesskit), exe ikonu ve sürüm bilgisi.
- **Dağıtım**: `scripts/build-release.ps1` ile zip paketi ve SHA-256 sağlama dosyası; etiketle tetiklenen otomatik GitHub Release iş akışı.
- **Lisans ve yasal belgeler**: AGPL-3.0-or-later `LICENSE`, ticari lisans, CLA, gizlilik (KVKK/GDPR) ve sorumluluk reddi belgeleri (taslak, hukukçu incelemesi önerilir).

### Changed
- Derleme `x86_64-pc-windows-msvc` araç zinciriyle yapılıyor (`rust-toolchain.toml` ile sabit); C çalışma zamanı statik bağlı, VC++ Redistributable gerekmez. Derlemek için rustup + Visual Studio 2022 Build Tools gerekir.
- CI MSVC araç zincirine geçirildi; `clippy` zorunlu adım. gnu araç zinciri yamaları kaldırıldı.
- Release profili tam optimizasyonla (`opt-level = 3`, `lto = "thin"`, `strip = true`) yapılandırıldı; hesap modülleri kütüphane (`lib.rs`) olarak ayrıldı.

### Fixed
- Multirotor ve uçan kanatta gövde dengesi ve statik marjin sınırları; kanat/kuyruk profili ayrımı (yatay, dikey, V kuyruk, uçan kanat winglet).
- Basit mod aerodinamiği: kanat etiketleri, `CL_max` için Reynolds bağımlılığı, kamber hesabı, birim ve sınır değerleri.
- Özel batarya akımı: sabit kanatta paralel hücre sayısının akımı katlama hatası.
- HTTPS bağlantıları Windows SChannel (`native-tls`) ile yapılıyor; TLS başlatılamazsa açık hata gösteriliyor.
- API anahtarı silme (Kimlik Bilgisi Yöneticisi'nden temizlenir), program kaldırmada başarısız adımların listelenmesi, hata raporu ve günlüklerde yol/kullanıcı/bilgisayar adı maskelemesi.
- FreeCAD çıktıları: Unicode (ör. Türkçe karakterli) yollarda ASCII geçici dizin; çıkışta FreeCAD iptali, zaman aşımı iletisi, süreç çıktısı sınırı.
- NaN değerli girdilerde sahne kararlılığı, winglet ok açısı sınırı, bayat GL hatası temizliği.
- Veri dosyalarında satır sonu (`.gitattributes`), dosya adı izin listesi, atomik yazma; testlerde canlı Ollama yalnız `WERSEUS_LIVE_OLLAMA=1` ile çalışır.
