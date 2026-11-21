# CAD Tasarım Referansları / CAD Design References

<!-- SPDX-License-Identifier: AGPL-3.0-or-later -->

## TR

Bu belge, parametrik CAD geometrisinde (`src/cad/geom.rs`, `src/cad/layout.rs`,
`src/cad/structure.rs`) kullanılan ölçülerin nereden geldiğini listeler. Her madde iki türden
biridir:

- **Kaynak** — yayımlanmış bir kitaptan veya yaygın donanım standardından gelen aralık/ölçü.
- **Proje varsayılanı** — kaynaktaki aralığın içinden ya da üretilebilirlik için seçilmiş tek
  değer. Bunlar kaynak değildir; kullanıcı veya ileride ayarlarla değiştirilebilir.

### 1. Kontrol yüzeyleri

- **Kaynak:** D. P. Raymer, *Aircraft Design: A Conceptual Approach*, "Control-Surface Sizing"
  bölümü: kanatçıklar tipik olarak yarı açıklığın yaklaşık %50–90'ında; irtifa ve istikamet
  dümenleri kuyruk kordunun yaklaşık %25–50'si.
- **Proje varsayılanı:** kord oranları ve açıklık aralıkları `src/control_surface.rs`
  (`defaults_for_project`) içindedir; CAD bunları yalnızca `Project::effective_control_surfaces()`
  üzerinden okur, kendi kopyasını tutmaz.
- **Menteşe pahı:** `hinge_bevel_deg` (varsayılan 45°) pah yüzünün menteşe düşeyiyle yaptığı
  açıdır: x_pah = x_menteşe + (t/2)·tan(açı). Aynı tanım hem CAD (`control_surface_profile`)
  hem 3B önizleme (`geom3d::structure`) tarafından kullanılır; CAD'de 20–60° aralığına
  sıkıştırılır.
- **Proje varsayılanı:** açıklık yönünde uç başına 0.5 mm çalışma boşluğu; ebeveyn kabuğun iç
  boşluğu menteşenin önünde biter (arka yalancı kiriş, `max_inner_x_frac`).

### 2. Dihedral ve burulma

- **Kaynak:** Raymer, *Aircraft Design*, "Wing Dihedral" (kanat konumuna göre dihedral
  yönergeleri) ve "Wing Twist" (uca doğru birkaç derecelik geometrik burulma); M. H. Sadraey,
  *Aircraft Design: A Systems Engineering Approach*, kanat tasarımı bölümü; K. Nickel ve
  M. Wohlfahrt, *Tailless Aircraft in Theory and Practice* (kuyruksuz uçakta washout).
- **Proje varsayılanı:** sabit kanat / VTOL için +3° dihedral ve −2° burulma; uçan kanat için
  +2° dihedral ve −3° burulma. Bu değerler kaynaklardaki aralıkların içinden seçilmiştir; proje
  JSON'unda henüz alan olarak yoktur (geriye uyumluluk için eklenmedi).

### 3. Gövde loftu, kanopi kapağı, iniş takımı oturma yüzeyi

- **Kaynak:** Raymer, *Aircraft Design*, "Configuration Layout and Loft" bölümü: gövde, boy
  boyunca birden çok istasyondaki kesitlerden loft edilir.
- **Proje varsayılanı:** 8 istasyon (`FUSELAGE_STATION_FRACS`), kabin bölgesinde alt karnın
  hafif düzleşmesi (kesit tepesi `diameter / 2` korunur), ön-orta üst güvertede köşe yarıçapı
  en çok 6 mm olan kapak kesimi. Kanat kökü güverteyi örtüyorsa kapak üretilmez.

### 4. Servo yuvası ve kablo kanalı

- **Kaynak:** 9 g sınıfı mikro servo gövdesi yaklaşık 22–23 × 12 mm (yaygın SG90 sınıfı
  üretici veri sayfaları).
- **Proje varsayılanı:** yuva 23 × 12 mm; ana kirişe en az 4 mm, menteşenin önünde; yerel kord
  ≥ 90 mm, yerel kalınlık ≥ 8 mm, bölme ≥ 40 mm şartları sağlanmazsa yuva üretilmez. Kablo
  kanalı Ø6 mm (ince profilde 0.55·(t − 2·et) ile sınırlı, 3 mm'nin altında üretilmez).

### 5. Multirotor gövdesi

- **Kaynak (donanım standardı):** uçuş kontrolcüsü montajı 30.5 × 30.5 mm (M3) ve
  20 × 20 mm (M2); bunlar FPV kontrolcü üreticilerinin yayımladığı yaygın montaj ölçüleridir.
- **Kaynak (donanım standardı):** motor montajı 16 × 16, 19 × 19 ve 25 × 25 mm. FPV motor
  veri sayfalarında bu sayılar karşılıklı iki delik arası mesafedir; projede
  `motor_mount_pattern_mm` bu nedenle cıvata dairesi çapı olarak kullanılır (delik konumu
  ±pattern/(2√2)).
- **Proje varsayılanı:** 2.5 mm alt plaka + 2.0 mm üst plaka, kol açıortaylarında
  Ø6 / Ø3.2 × 26 mm (M3) dikmeler, Ø16 mm merkez kablo deliği; kol genişliği motor desenine göre
  24 / 28 / 34 mm.

---

## EN

This document lists where the dimensions used by the parametric CAD geometry come from. Each
item is either a **source** (a range or size from a published book or common hardware standard)
or a **project default** (a single value picked inside that range, or for manufacturability; not
a sourced number).

### 1. Control surfaces

- **Source:** D. P. Raymer, *Aircraft Design: A Conceptual Approach*, "Control-Surface Sizing":
  ailerons typically span about 50–90% of the semispan; elevators and rudders are typically about
  25–50% of the tail chord.
- **Project default:** chord fractions and span ranges live in `src/control_surface.rs`
  (`defaults_for_project`); CAD reads them only through `Project::effective_control_surfaces()`.
- **Hinge bevel:** `hinge_bevel_deg` (default 45°) is the angle between the bevel face and the
  hinge normal: x_bevel = x_hinge + (t/2)·tan(angle). The same definition is used by CAD
  (`control_surface_profile`) and the 3D preview (`geom3d::structure`); CAD clamps it to 20–60°.
- **Project default:** 0.5 mm spanwise running clearance per end; the parent shell's inner void
  ends ahead of the hinge (rear false spar, `max_inner_x_frac`).

### 2. Dihedral and twist

- **Source:** Raymer, "Wing Dihedral" (dihedral guidelines by wing position) and "Wing Twist"
  (a few degrees of geometric washout); M. H. Sadraey, *Aircraft Design: A Systems Engineering
  Approach*, wing design chapter; K. Nickel and M. Wohlfahrt, *Tailless Aircraft in Theory and
  Practice* (washout on tailless aircraft).
- **Project default:** +3° dihedral / −2° twist for fixed wing and VTOL; +2° / −3° for the flying
  wing. Not yet a project JSON field (kept out for backward compatibility).

### 3. Fuselage loft, canopy hatch, gear seat

- **Source:** Raymer, "Configuration Layout and Loft": the fuselage is lofted through cross
  sections at several stations.
- **Project default:** 8 stations (`FUSELAGE_STATION_FRACS`), slight belly flattening in the
  cabin (crown stays at `diameter / 2`), a forward-mid deck hatch with corner radius ≤ 6 mm,
  omitted when the wing root covers the deck.

### 4. Servo pocket and wire channel

- **Source:** 9 g class micro servo body is about 22–23 × 12 mm (common SG90-class manufacturer
  datasheets).
- **Project default:** 23 × 12 mm pocket, ≥ 4 mm from the main spar and ahead of the hinge;
  skipped unless local chord ≥ 90 mm, thickness ≥ 8 mm and bay ≥ 40 mm. Ø6 mm wire channel
  (limited to 0.55·(t − 2·wall) on thin airfoils, skipped below 3 mm).

### 5. Multirotor frame

- **Source (hardware standard):** flight controller mounting 30.5 × 30.5 mm (M3) and 20 × 20 mm
  (M2), as published by FPV flight controller makers.
- **Source (hardware standard):** motor mounting 16 × 16, 19 × 19 and 25 × 25 mm. On FPV motor
  datasheets these are distances between opposite holes, so `motor_mount_pattern_mm` is used as
  a bolt circle diameter (holes at ±pattern/(2√2)).
- **Project default:** 2.5 mm bottom plate + 2.0 mm top plate, Ø6 / Ø3.2 × 26 mm (M3) standoffs on
  the arm bisectors, Ø16 mm center wiring hole; arm width 24 / 28 / 34 mm by motor pattern.
