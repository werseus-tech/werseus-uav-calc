# Değişiklik Günlüğü (Changelog)

Bu projedeki tüm önemli değişiklikler bu dosyada belgelenecektir.
Format [Keep a Changelog](https://keepachangelog.com/tr/1.1.0/) standardına dayanmaktadır.

## [Unreleased]

### Added
- **Rüzgârlı görev yarıçapı**: Uçuş süresi ve Multirotor sekmelerinde rüzgâr hızı ve yönü girişi; gidiş-dönüş yarıçapı durgun havada (menzilin yarısı), girilen rüzgârda, rota boyunca rüzgârda (en kötü yön) ve yan rüzgârda gösterilir (rüzgâr üçgeni). Sabit kanatta rüzgârda en iyi yarıçap ve onu veren hava hızı da gösterilir. Rüzgâr 0 iken sonuç eski menzilin yarısıyla aynıdır; eski projeler rüzgârsız açılır.
- **UIUC pervane doğrulaması**: pervane modeli UIUC Propeller Data Site rüzgâr tüneli verileriyle (APC 10x4.7SF, 10x7E, 9x6E, 11x4.7SF) karşılaştırılır; bulunan sapmalar (statik CT %5–19 düşük, yüksek ilerleme oranında itki eksik) `docs/accuracy.md` içinde açıkça belirtildi.
- **Kontrol yüzeyi etkinliği**: AVL dışa aktarımı kontrol yüzeylerinden `CONTROL` blokları yazar (kanatçık, irtifa/istikamet dümeni, elevon, ruddervator, flap). Kontrol ayarı sekmesi tam kanatçıkta yatış sarmal açısını (pb/2V), seyirde yatış hızını ve irtifa dümeni kontrol gücünü (Cm_δe) gösterir.
- Simülatörde motor sargı sıcaklığı: her motorun sargısı yüke göre birinci dereceden gecikmeyle ısınır (zaman sabiti 120 s, varsayım), direnç bakırın 0,00393/K katsayısıyla değişir. Simülatör telemetrisine en sıcak sargı sıcaklığı eklendi.
- Güç sistemi sekmesinde kullanılabilir şarjın sonundaki (1 − DoD) motor gerilimi satırı.

### Changed
- **Batarya gerilimi artık hücre kimyasının açık devre gerilimi (OCV) eğrisini izler** (LiPo, LiHV, Li-ion NMC, LiFePO4): `V = OCV(SoC) − I·R0`. Uçuş süreleri, eğri üzerinde sabit güçle boşalma ve paket iç direnci kaybıyla hesaplanır. Bu tek kaynak hesaplar, itki eğrileri, görev enerjisi, güç sistemi, uçuş kaydı pil kapasitesi tahmini ve simülatör tarafından kullanılır (simülatördeki doğrusal 0,88–1,14 × anma modeli kaldırıldı). **Sonuçlar değişir**: örnek projelerde (Li-ion P42A) uçuş süreleri %4–7 artar (ör. quad_250_x askı 20,62 → 21,49 dk, fixed_wing_2kg_1600mm seyir 80,49 → 85,14 dk); ayrıntılar ve kaynaklar `docs/accuracy.md` içinde. Eğriler tek bir hücrenin ölçümü değil, temsilî ders kitabı eğrileridir.
- Güç sistemi sekmesi artık hesaplarla aynı paket iç direncini kullanır (önceden kimyaya göre ayrı bir kestirim vardı).
- Excel dışa aktarımında uçuş süresi formülüne batarya teslim katsayısı (`k_bat`) eklendi.
- Simülatör–hesap uçuş süresi karşılaştırması artık tüm boşalma boyunca ölçülür; fark %0,5'in altında, test payı %10'dan %3'e indirildi.

## [0.0.3] - 2026-11-20

Optimizasyon, üç seviyeli formül açıklamaları, hesaplarla tutarlı uçuş simülatörü, yarışma desteği, ölçüm verisiyle kalibrasyon ve Linux sürümü.

### Added
- **Linux desteği (x86_64)**: Ubuntu 22.04 üzerinde derlenen `tar.gz` paketi (X11 ve Wayland); CI'da Linux işi ve sürüme Linux paketi eklendi. Linux'ta API anahtarları yalnız oturum boyunca bellekte tutulur, diske yazılmaz.
- **Optimizasyon**: görev gereksinimlerinden (uçuş süresi, MTOW, maliyet) kanat açıklığı, narinlik, batarya, motor ve pervane taraması; kütle/süre/maliyet Pareto grafiği, "neden en iyi?" açıklaması ve onayınızla tek tıkla tasarıma uygulama. Pervaneler yalnız standart katalogdan seçilir (sabit kanat ve multirotor ayrı; ölçü ve kanat sayısı; kendi pervanenizi ekleyebilirsiniz; multirotorda hatve de taranır; gövdeye sığanlar).
- **Üç seviyede formül açıklamaları**: her formül Basit (formülsüz günlük dil), Gelişmiş (formül, sembol açıklaması ve sizin değerlerinizle adım adım) ve Uzman (tam formül, varsayımlar, geçerlilik sınırı, kaynak) düzeyinde anlatılır. Formüller ders kitabı gibi dizilir (kesir, kök, üst/alt simge, Yunan harfleri).
- **Üç seviyeli mod ve aşama gruplu gezinme**: Basit / Gelişmiş / Uzman seçimi tek yerden yapılır; sekmeler tasarım aşamalarına göre gruplanır ve kapanabilir. Önkoşulu eksik adımlar gizlenmez, kilitli görünür ve eksik adıma giden bağlantı gösterilir. Optimizasyon, Uçuş simülatöründen önceki isteğe bağlı son adımdır; çalıştırmadan "İleri" ile geçilebilir.
- **Hesap doğrulama**: ortak fizik çekirdeği için kopya önleyici test, referans uçak doğrulama paketi ve doğruluk payları belgesi (`docs/accuracy.md`).
- **Yarışma desteği** (Gelişmiş seviyede "Yarışma" sekmesi): TEKNOFEST (sabit kanat, döner kanat) ve SAE Aero (Regular, Micro, Advanced) örnek şablonları. Kural değerleri yalnızca örnektir ve her yıl değişir; sınırları o yılın resmî şartnamesiyle doğrulayın. Sınırlar düzenlenebilir, kurallar açılıp kapatılabilir, kendi kuralınızı ekleyebilirsiniz. Kural kontrolü (geçti / kaldı / uygulanmaz / bilinmiyor, pay ile); mevcut tasarımı kayıtlı bir proje dosyasıyla yan yana karşılaştırma. XFLR5 uçak XML'i ve `.dat` profil dosyası (Selig ve Lednicer) içe/dışa aktarma, AVL geometri dışa aktarma.
- **Ölçüm verisiyle kalibrasyon** (Uzman seviyede İtki standı ve Uçuş kaydı sekmeleri): itki standı verisinden CT, itki, motor verimi ve motor başına bekleme akımı; uçuş kaydının kararlı askı/seyir bölümlerinden toplam güç, CD0 (sabit kanat) ve pil kapasitesi katsayıları önerilir. Uyum kalitesi (R², nokta/bölüm hata tabloları), önce/sonra tahmin karşılaştırması, zayıf uyum ve sınırlanan katsayı uyarıları. Düzeltmeler yalnız onay penceresinde onaylarsanız uygulanır ve sıfırlanabilir; uygulanmamış katsayılar hiçbir sonucu değiştirmez.
- **Uçuş kaydı oynatma (3D simülatör)**: Uçuş kaydı sekmesiyle aynı CSV okuyucusuyla yüklenen bir kayıtta araç, fizik yerine kaydedilen konum ve duruşla hareket eder; oynat/duraklat, 0,5×–4× hız, zaman kaydırıcısı, 3D görünümde kayıtlı yol çizgisi (dağların arkası gizlenir) ve göstergede kayıt ile model değerleri yan yana. "Model" sütunu kayıt boyunca ayrı bir fizik koşusu değildir; tasarımın o hava yoğunluğundaki sabit seyir/askı değerlerini gösterir. GPS ya da duruş sütunu olmayan kayıtlar için açıklama, yol çıkarılamayan kayıtlar için hata mesajı.
- **Rüzgâr görünümü**: 3D görünümde rüzgârla akan çizgiler ve rüzgâr tulumu (arazinin arkasında kalanlar gizlenir); göstergede yön, hız ve hamle uyarısı.

### Changed
- **Uçuş simülatörü hesaplarla tutarlı**: motor, ESC, pervane ve pil artık itki eğrileri sekmesindeki (ve optimizasyondaki) modelle çalışır; itki, devir ve güç irtifaya ve hava sıcaklığına göre değişir. Pist yüksekliği ve ISA sıcaklık farkı (sıcak/soğuk gün) ayarı; göstergede basınç, sıcaklık, yoğunluk ve yoğunluk irtifası. Simülatörde hesapla karşılaştırma tablosu (tutunma kaybı hızı, kalkış koşusu, tırmanma, süzülme, dönüş, seyir/askı gücü, uçuş süresi, statik itki) ve bunları örnek projelerde sınayan otomatik testler. Kalkış koşusu ve kalkış hızı bu nedenle daha gerçekçi (kalkış ~1,16 × tutunma kaybı hızında).
- **Simülatörde ölçüm kalibrasyonu**: uygulanan kalibrasyon katsayıları (CT, itki, FM, motor verimi, CD0, pil kapasitesi, bekleme akımı) simülatörde de hesaplardaki gibi kullanılır; uçuş kaydından gelen toplam güç katsayısı simülatöre uygulanmaz (simülatör fiziksel modeldir).
- Üst çubuktaki Uzman düğmesi ve ayrı öğretmen seviye seçimi, tek bir üç seviyeli seçimle birleştirildi; formül ve ders açıklamaları da bu seviyeyi izler. Eski projeler açılırken seviye kayıtlı ayarlardan otomatik belirlenir, sonuçlar değişmez.
- Temel değerler (MTOW, uçuş süresi, tutunma kaybı hızı veya askı gazı, statik marj veya T/W, uyarı durumu) artık alttaki özet şeridinde tek yerde gösterilir; ayrıntılar Özet sekmesinde kalır.
- Aynı fizik formülleri (devir, indüklenmiş hız, hava yoğunluğu, kablo kesiti) tek ortak modülde toplandı.
- "En iyileyici" adı "Optimizasyon" oldu.
- **Rüzgâr tüneli**: canlı tünelin panel yöntemiyle karşılaştırması (eğilim aynı, kaldırma eğimi düşük, sürükleme yüksek) ekranda ve testte belirtildi.

### Fixed
- Pervane eğrilerinde sıfır ilerleme katsayısı (cp0) adımı yok sayılıyor, pervane verimi %100'ü aşabiliyordu.
- Optimizasyon: en küçük pervanenin hep kazanması, zayıf itki/ağırlık sınırları, geçersiz aralıkta NaN, sekmeler arası uçuş süresi farkı (Uçuş süresi sekmesi iki değer ve açıklama gösterir).
- Formül gösteriminde eksi sıfır, Yunan harflerinin italik dizimi ve iç içe parantez sınırı.
- Linux'ta derlemeyi bozan Windows'a özgü kimlik bilgisi ve CAD çalıştırıcı kodları.
- Dağ ortamında havadan başlangıçta uçak birkaç saniyede araziye çarpıyordu; başlangıç yüksekliği ilk uçuş yolundaki araziye göre seçilir. Kamera araziye girmez; ortam değiştirince uçuş (ve kaza durumu) sıfırlanır.
- Tasarım noktasında hız alanına girilen değer bir sonraki karede hazır değere geri dönüyordu.
- "İleri" düğmesi adımları atlıyordu (1 → 3 → 5); artık soldaki listeyi sırayla izler.
- Geometri sekmesinde `.dat` profil yükleme hataları artık gösteriliyor.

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
