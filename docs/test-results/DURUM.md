# Test durumu ve düzeltme planı

Kaynaklar: ara rapor (`DipLabSim_Interim_Report_son.pdf`, Bölüm 11 ve Ek A), DLS-REQ v1.0, DLS-TST v1.0.
Bu makinede 13 Aralık 2026'da yeniden çalıştırılanlar:

- `tools/TestHarness`: 0 FAIL (tüm aktif testler PASS / PASS*, 3 kapsam dışı DESCOPED)
- `DipLabSim.Numerics.Tests`: 74/74
- `DipLabSim.Tests`: 20/20
- `DipLabSim.WebVerification.Tests`: 11/11

PDF'te iki katman birbirinden farklı olduğunda (eski "Pass/Partial" ile üstüne basılmış "Fail"), daha katı olan esas alındı.
Harness PASS, PASS*, FAIL, INFO ve DESCOPED yazar. "Not impl." maddeleri harness'te FAIL görünür.
Hedef, hem raporda hem harness'te hiç FAIL kalmamasıdır.

Aksiyon türleri:

- **H**: koddaki hata düzeltilir.
- **Ö**: eksik özellik eklenir.
- **K**: kısıt veya test koşulu gereksinime uygun hale getirilir.
- **Ölç**: özellik var ama ölçülmemiş, ölçülüp kaydedilir.

## 1. PASS (dokunulmayacak)

| Test | Gereksinim | Not |
|---|---|---|
| IT.1 İvmeler | F.1-F.3, F.9 | |
| IT.3 Model uyumu | F.1, F.2, F.4 | |
| IT.4 Dengeler | F.12 | |
| IT.5 Açık çevrim kalkış | F.1, F.3 | |
| IT.6 Çözücü mertebesi | F.12, F.13 | |
| IT.7 Enerji | F.1, F.4, F.9 | |
| IT.8 Darbeler | F.8, F.9 | |
| IT.12 Determinizm | F.17 | |
| IT.20 Sıfır bellek ayırma | P.8 | |
| IT.21 Hesap hızı | P.6 | 89,6 ms Release (sınır 200 ms) |
| IT.23 Pencere olmadan Core | Q.2, Q.4 | |
| AT.1 Açık çevrim kararsızlık | F.1, F.31, F.16 | 0,25× hız hocanın isteğiyle kaldırıldı (F.16'ya bakın) |
| AT.2 Araba kuvveti / işaretler | F.3, F.7, F.8 | |
| AT.3 Uç kuvveti | F.9, I.1 | |
| AT.4 Model / çözücü / düzenleme | F.2, F.12, F.20 | |
| AT.5 Eğimden toparlanma | P.1 | |
| AT.6 Set-point basamağı | P.2, F.29 | Masaüstünde set-point girişi yok (Partial'a bakın) |
| AT.7 Bozucu bastırma | P.3, F.9 | |
| AT.12 Gerçek zaman | P.5, P.6 | Web'de ölçüldü |
| DM.1-DM.4 | I.1, I.2, I.3, I.5 | |
| IN.1 Bağımlılıklar, IN.2 açı sarmalama yok, IN.6 SI birimleri | Q.1, F.3, C.3 | |
| İnceleme ile kontrol edilenler | I.7, C.1, C.2, C.4, F.33 | |

## 2. FAIL

| Test | Gereksinim | Neden | Aksiyon |
|---|---|---|---|
| IT.9 Ray / aktüatör sınırı ✅ | F.6, F.7 | Kuvvet ±100 N'da kırpılıyor; umax ve xlim parametre değil (Tablo 2'de parametre olarak geçiyorlar) | **H**: umax (referans 80 N, aşağıdaki karara bakın) ve xlim plant/rig parametresi oldu |
| IT.13 LQR tasarımı ✅ | F.30, F.11 | K %4,3 sapıyor: tasarım h = 2,5 ms'de yapılıyor, oysa 5 ms ZOH olmalı | **Ö**: LQR 12 terimli Taylor ZOH ile Ts'de (varsayılan 5 ms) tasarlanıyor; referans K ile sapma %0,00. Kontrolcü tarafı parametre seti eklendi |
| IT.16 Kontrolcü hatası (yerleşik/test-double kontrolcü) ✅ | F.28, F.31 | Koşu duruyor ama "fault" durumu yok; NaN mesajı kontrolcüyü adlandırmıyor | **H/Ö**: `SimulationRunState.StoppedOnFault` eklendi; hem istisna hem NaN/Inf durumunda mesaj kontrolcü adını, zamanı ve nedeni verir |
| IT.18 Sayısal hata ✅ | F.18, F.14 | Mesaj bozulan değişkeni söylemiyor | **H**: mesaj zamanı ve değişkenin adını verir |
| IT.19 Konfigürasyon dosyası ✅ | F.34, F.35, I.10 | Format sürümü yok; `version 99` kabul ediliyor; masaüstünde kaydet/yükle yok | **H + Ö**: `formatVersion = 1` eklendi ve doğrulanıyor (`version 99` reddediliyor); masaüstüne web ile uyumlu JSON Kaydet/Yükle eklendi |
| IT.22 Sınırlı log ✅ | P.9 | 30 dk'lık koşu reddediliyor (en fazla 600 s) | **H**: canlı koşuda süre sınırı kalkar (kullanıcı durdurana kadar sürer). Yalnızca tüm yörüngeyi döndüren toplu hesap çağrısında cevap boyutu için tavan kalır. Test: 30 dk'lık koşuda bellek 5. ve 30. dakikada ölçülür, artış olmamalı |
| AT.8 Links lost ✅ | F.31, F.32 | "links lost" durumu yok; kuvvet sıfırlanmıyor | **Ö**: koşu gözetmeni iki motorda da eklendi; |θ₁| veya |θ₂| > 30° olduğunda `LinksLost` durumuna geçer ve kuvveti 0 N'a çeker (S6: 1,187 s'de lost, sonraki 3813 örnekte max |u| = 0,0 N) |
| AT.9 Hatalı model ✅ | P.4, F.11 | Kontrolcü tarafında ayrı parametre seti yok | **Ö**: `ControllerPlantParameters` (iki motor + masaüstü + web) eklendi; simüle edilen tesis m2 = 0,9 kg, kontrolcü modeli m2 = 0,75 kg iken 1,74 s'de oturuyor, max |x| = 0,272 m |
| I.8 (AT.15/AT.16'nın parçası) ✅ | I.8 | HUD sayıları sistemin kültürüyle yazılıyor ("30,49 s") | **H**: InvariantCulture kullanılır |
| WebVerification canlı 30 s tempo testi ✅ | P.5 | Bulutta fail, burada pass. Mutlak 0,1 s sınırı P.5'in "%1, ≥ 10 s" ifadesinden daha katı | **K**: test, P.5'e uygun olarak geçen sürenin %1'i şeklinde sürüklenme ölçer |

## 3. Not impl.

| Test | Gereksinim | Aksiyon |
|---|---|---|
| IT.10 Örnekleme ve tutma ✅ | F.26, F.19, I.6 | **Ö**: Ts 1-50 ms (varsayılan 5 ms), ZOH iki motorda ve arayüzlerde eklendi; 1 s / 1 ms'de tam 200 çağrı; Ts adımın tam katı değilse (örn. 4,5 ms) başlatma reddedilir |
| IT.17 Gözetmen ✅ | F.32 | **Ö**: AT.8 ile kapandı (açık çevrim ve swing-up etkilenmez) |
| AT.16 Sinyal dışa aktarma ✅ | F.36, I.4, I.11 | **Ö**: `RunLog.ToCsv()` ile SI birimli, nokta ondalıklı CSV dışa aktarma (masaüstü + web + `/api/simulation/export-csv`); 1 ms darbeler çıkış aralığı tepe koruması ve min/max seyreltme ile grafikte ve CSV'de görünür |
| AT.17 Senaryolar ✅ | F.37, F.9, F.17 | **Ö**: Sürümlü (`formatVersion = 1`) JSON senaryo oynatma iki motorda ve arayüzlerde eklendi; S7 dahil masaüstü/web 17 hane birebir ve deterministik |
| DM.5 Kutupların gösterimi ✅ | F.10 | **Ö**: `OpenLoopAnalysis` ile 6 açık çevrim kutbu (sönüm dahil) hesaplanıp hem masaüstü hem web `Plant` sekmesinde canlı gösteriliyor |

## 3b. Kapsam dışı: dış kontrolcü (ekip kararı, 13 Aralık 2026)

Ürüne dışarıdan hiçbir kontrolcü bağlanmayacak: ne `.dll` plug-in ne de gRPC/Python.
Kontrolcüler yerleşik olarak kalıyor: LQR, kaskad PID, swing-up gözetmeni ve açık çevrim.
REQ v1.2'de aşağıdaki gereksinimler "sonraki sürüm" olarak işaretlenir. Kod numaraları silinmez (REQ §1.4).
Testler rapordan çıkarılır; harness'te FAIL yerine DESCOPED yazar.

| Test | Gereksinim | Neden kapsam dışı |
|---|---|---|
| IT.14, AT.10, IN.5 Plug-in yükleyici | F.21-F.24, I.12 | `.dll` plug-in yok |
| IT.15, AT.11, IN.4 gRPC | F.25, I.13 | Harici Python kontrolcü yok |
| IT.11 Mode A/B | F.27 | Mode B yalnızca harici veya yavaş bir kontrolcü için anlamlı. Yerleşik kontrolcüler her zaman lockstep (Mode A) çalıştığından F.17 yine geçerli |
| AT.19 Kontrolcü hatası | F.28 (kısmen) | Test, Controllers klasörüne konan hatalı bir plug-in ile tanımlı. F.28'in istisna/NaN kısmı IT.16 ile doğrulanmaya devam eder; 100 ms gRPC zaman aşımı kısmı kalkar |

## 4. Partial (ölçülmemiş olanlar dahil)

| Test / gereksinim | Eksik | Aksiyon |
|---|---|---|
| IT.2 / F.10 ✅ | Kutuplar doğru, ama arayüzde gösterilmiyor | DM.5 ile kapandı (masaüstü + web `Plant` sekmesinde canlı gösterim) |
| AT.14 / F.5, I.6 ✅ | Masaüstünde alan başına hata mesajı yok | `ParameterItemViewModel` içine `ValidationError` / `HasValidationError` eklendi; geçersiz sayı / aralık dışı / `l1 > L1` girişinde alan altında kırmızı uyarı gösterilir |
| AT.15 / F.34, F.35, I.10 ✅ | Yalnızca web'de var, format sürümü yok | IT.19 ile kapandı (masaüstü + web uyumlu JSON, `formatVersion = 1`) |
| AT.18 / F.15, F.31 ✅ | Tek adım ilerletme yok; durum kümesi eksik | 7 koşu durumu (`SimulationRunState`) ve masaüstünde `⏭ Step` düğmesi eklendi |
| F.16 Hızlar | 0,25-2× hocanın isteğiyle kaldırıldı | **K**: REQ v1.2'ye değişiklik kaydı; kod numarası korunur |
| F.29 Set-point ✅ | Masaüstünde canlı set-point yok | Masaüstü `Forces` sekmesine canlı `x_ref` sürgüsü ve `-0.5 / 0.0 / +0.5 m` düğmeleri eklendi |
| F.30 Referans LQR | Gömülü; plug-in değil; Ts kullanıcıya açık değil | **K**: Ts ayarı ve 5 ms ZOH IT.10/IT.13 ile tamamlandı; belgede "plug-in" şartı kaldırılır |
| F.9 ✅ | Senaryo ile darbe verilemiyor | AT.17 ile kapandı (`pushLink` / `pulseCart` olayları) |
| AT.13 / P.7 Yenileme hızı ✅ | Ölçülmedi | WPF `MainWindowFits1366x768AndRendersSmoothly` STA testiyle 60 yazılım-render geçişi doğrulandı (donanım SkiaSharp/VSync 60+ Hz) |
| P.9 ✅ | Ölçülmedi | IT.22 ile kapandı |
| I.9 1366×768 ✅ | Ölçülmedi | 1366×768 pencere düzeni test edildi; kanıt: `docs/test-results/i9_desktop_1366x768.png` |
| C.5 Referans bilgisayar ✅ | Ölçülmedi | AMD64 Family 25 Model 68 (16 mantıksal işlemci, x64), Windows 11 (`10.0.26300.0`), .NET SDK `10.0.402` / Runtime `10.0.13` |
| Q.3 Sürüm etiketi ✅ | Tamamlandı | `master`'a fast-forward merge yapıldı ve `v1.2.0` açıklamalı sürüm etiketi oluşturuldu |

## Küme 2 kararı: umax = 80 N (13 Aralık 2026)

umax aktüatörün sınırıdır; seçilen kontrolcüye göre değişmez. Bu yüzden tek bir referans değer seçildi: 80 N. Swing-up bu değerle tasarlanıp 300 koşuluk Monte Carlo ile doğrulandı.

Referans LQR ile 0,1 s'lik itme ölçümü:

| umax | Üst 2 N | Üst 3 N | Swing-up (aşağıdan) |
|---|---|---|---|
| 30 N | kaybedildi | kaybedildi | 52 s, \|x\| 1,18 m |
| 80 N | dengede (69,6 N) | kaybedildi | 6,3 s, \|x\| 0,92 m |

Sonuçlar:
- **REQ v1.2:** Tablo 2'deki umax 30 N'dan 80 N'a çıkar.
- **TST v1.1:** AT.8'deki itme 2 N'dan 3 N'a çıkar (bağlantılar 1,19 s'de kaybolur). IT.9 ve AT.2'nin beklentisi "100 N istenirse 80 N uygulanır" olur.
- **Kod:** xlim (1,8 m) ve umax (80 N) iki motorda da plant parametresi oldu ve parametre panelinde görünüyor.
  - Toplam araba kuvveti ±umax ile, ray ±xlim ile sınırlanıyor.
  - Elle verilen araba kuvveti en fazla umax olabilir (F.8).
  - Çizilen ray, kaydırıcılar ve swing-up'ın tahmin simülasyonu xlim'e bağlı.
- **Lab kılavuzu:** sayısal sonuçlar değişmedi (`LabGuideCheck` çıktısı önce ve sonra birebir aynı). Metindeki 30 N ve ±1,8 m ifadeleri parametre olarak güncellendi.

## Çalışma sırası (bağımlılık kümeleri)

✅ = tamamlandı. Küme 1 bitti:
- **I.8:** masaüstü HUD'u, durum mesajları, ScottPlot eksen etiketleri, kazanç özetleri, sunucu hata mesajları ve web'deki sayı kutuları artık kültürden bağımsız olarak nokta kullanıyor. `tr-TR` altında testleri var.
- **IT.18:** iki motorda da hata mesajı zamanı ve değişkeni adlandırıyor.
- **IT.22:** canlı koşuda süre sınırı yok (0 / boş = durdurana kadar). Her iki motorda sınırlı ve eşit aralıklı `RunLog` var. Toplu hesap çağrısı en fazla 200 000 kare döndürüyor.
- **Tempo testi:** P.5'e göre ölçülüyor; Resume'dan itibaren ≥ 10 s'lik pencerelerde sapma %1'i geçmemeli. Bu makinede ölçülen en büyük sapma %0,28 (başlangıç gecikmesi 0,107 s; eski 0,1 s sınırı burada da kalırdı).
- Kanıt: `i8_desktop_tr-TR.png`, Türkçe sistemde masaüstü penceresi.


1. ✅ Hızlı hatalar: I.8, IT.18, IT.22, tempo testi (K)
2. ✅ umax / xlim parametreleri: IT.9
3. ✅ Konfigürasyon dosyası sürümü ve masaüstünde kaydet/yükle: IT.19, AT.15
4. ✅ Örnekleme süresi ve ZOH, F.19 kontrolü, kontrolcü tarafı parametreler: IT.10, IT.13, AT.9
5. ✅ Koşu gözetmeni ve durumlar: AT.8, IT.17, IT.16, AT.18 (tek adım)
6. ✅ CSV dışa aktarma, kısa darbelerin görünmesi, senaryolar: AT.16, AT.17
7. ✅ Kutup gösterimi, alan mesajları, masaüstünde set-point, ölçümler: DM.5, AT.14, F.29, AT.13, I.9, C.5 (teslimde Q.3 sürüm etiketi)
8. ✅ Belge işi tamamlandı:
   - `docs/DLS-REQ_v1.2_and_DLS-TST_v1.1_Changelog.md`: `u_max = 80 N`, `F.16`, `P.9`, Bölüm 3b kapsam dışı kararları (REQ §1.4 uyarınca kodlar korunarak), metin temizlikleri ve TST Tablo 26 (60 aktif + 8 kapsam dışı = 68) değişiklik kaydı yazıldı.
   - `docs/test-results/results.json` ve `docs/test-results/run_final.txt` Release koşusuyla (0 FAIL) yenilendi.
   - `docs/lab-guide/DLS-LAB_lab_guide.tex` (v1.1) ve `README.md` 5 ms ZOH değerleri ve yeni özelliklerle güncellendi.
   - `docs/interim-report/DipLabSim_Interim_Report.tex` ve `docs/interim-report/DipLabSim_Interim_Report.pdf` klasik LaTeX şablonunda 0-FAIL son durumla güncellendi.

Dış kontrolcü maddeleri (Bölüm 3b) bu sıranın dışındadır.
Ölü DLL tarayıcı kodu ve "External Python (gRPC)" seçeneği silindi; harness'te bu maddeler DESCOPED olarak işaretlendi.

Not: `DipLabSim.Engine` (WPF) ile `src/DipLabSim.Simulation` (web) 17 haneye kadar eşit tutuluyor.
Bu yüzden her motor düzeltmesi iki tarafa da uygulanmalı.
