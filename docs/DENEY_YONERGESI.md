# DipLabSim — Çift Ters Sarkaç Laboratuvarı Deney Yönergesi

Bu yönerge, **DipLabSim (Double Inverted Pendulum on a Cart — DIPC)** masaüstü simülatörünü ilk kez kullanacak öğrenciler için hazırlanmıştır. Uygulamanın başlatılmasından deney senaryolarının yürütülmesine, grafiklerin incelenip rapor için dışa aktarılmasına kadar tüm adımları kapsar.

---

## 1. Deneyin Amacı ve Sistem Tanıtımı

Bu deneyde yatay bir ray üzerinde hareket eden bir araba ve arabaya seri bağlı iki rijit sarkaç çubuğundan oluşan **Çift Ters Sarkaç (DIPC)** sisteminin açık çevrim dinamiği ile kapalı çevrim dengeleme/kaldırma kontrolü incelenir.

### Durum Değişkenleri ve İşaret Kuralları
Sistemin 6 boyutlu durum vektörü şöyledir:

$$z = [x,\ \theta_1,\ \theta_2,\ \dot{x},\ \dot{\theta}_1,\ \dot{\theta}_2]^T$$

- **$x$ [m]:** Arabanın yatay konumu (pozitif yön sağa, ray aralığı `[-1.8 m, +1.8 m]`).
- **$\theta_1$ [rad]:** Alt çubuğun düşey yukarı eksenden ölçülen **mutlak** açısı (`0` = tam dik yukarı, `±π` = aşağı sarkık, pozitif yön saat yönü / sağa yatış).
- **$\theta_2$ [rad]:** Üst çubuğun düşey yukarı eksenden ölçülen **mutlak** açısı (alt çubuğa göre bağıl değildir; `0` = tam dik yukarı, `±π` = aşağı sarkık).
- **$\dot{x}$ [m/s], $\dot{\theta}_1$ [rad/s], $\dot{\theta}_2$ [rad/s]:** Sırasıyla arabanın çizgisel hızı ile alt ve üst çubukların açısal hızları.
- **$u$ [N]:** Arabaya uygulanan yatay kontrol kuvveti (eklem motoru yoktur).

---

## 2. Kurulum ve Uygulamayı Başlatma

### Gereksinimler
- **Windows (x64)** işletim sistemi (uygulama WPF masaüstü arayüzüdür; tarayıcıda çalışmaz).
- **.NET 10 SDK** (yalnızca Runtime değil, SDK kurulmalıdır).
  - Yüklü olduğunu doğrulamak için PowerShell / Terminal'de şu komutu çalıştırın:
    ```powershell
    dotnet --list-sdks
    ```
  - Çıktıda `10.0.xxx` sürümünü görmelisiniz.

### Uygulamayı Başlatma
1. Proje kök klasöründe (`DoubleInvertedPendulumLab`) bir terminal açın.
2. Aşağıdaki komutu çalıştırın (ilk çalıştırmada NuGet paketlerinin geri yüklenmesi için internet gerekir):
   ```powershell
   dotnet run --project DipLabSim.UI/DipLabSim.UI.csproj
   ```
3. **DipLabSim — Double Inverted Pendulum Laboratory Simulator** masaüstü penceresi açılacaktır.

*(Opsiyonel doğrulama: İstediğiniz zaman numerik ve arayüz testlerini çalıştırmak için `dotnet test DipLabSim.Numerics.Tests` ve `dotnet test DipLabSim.Tests` komutlarını kullanabilirsiniz.)*

---

## 3. Arayüzün Genel Yapısı

Pencere dört ana bölgeden oluşur:

1. **Üst Araç Çubuğu (Transport & Seçim Çubuğu):**
   - **`Plant`:** Fiziksel hareket denklemleri modeli (`Model 1: Euler–Lagrange` veya `Model 2: Newton–Euler`).
   - **`Controller`:** Kontrol algoritması seçimi (`LQR`, `Cascade PID`, `Swing-Up Supervisor`, `None (Open-Loop)`).
   - **`Solver`:** Sayısal integrasyon yöntemi.
   - **`dt [s]`:** Sabit fizik zaman adımı (`0.0001` – `0.01 s`, varsayılan `0.001 s`).
   - **`▶ Play` / `⏸ Pause`:** Simülasyonu başlatır ve duraklatır. Simülasyon her zaman **gerçek zamanlı (`1x`)** akar.
   - **`⏮ Reset`:** Simülasyonu `t = 0` anına ve `Initial State` sekmesindeki konumlara (tüm hızlar sıfır olacak şekilde) döndürür.
   - **`Export PNG` (sağ üst):** Üç telemetri grafiğini tek bir yüksek çözünürlüklü PNG dosyası olarak kaydeder.
   > **Önemli:** `Plant`, `Controller`, `Solver`, `dt` seçimleri ile sol paneldeki `Plant`, `Controller` ve `Initial State` sekmeleri yalnızca simülasyon **duraklatılmışken (`⏸ PAUSED`)** düzenlenebilir. `Forces` sekmesi, grafik Y-ekseni yakınlaştırma kontrolleri ve `Export PNG` simülasyon çalışırken de kullanılabilir.

2. **Sol Kontrol Paneli (4 Sekme):**
   - `Plant`: Fiziksel sistem parametreleri.
   - `Controller`: Seçili kontrolcünün kazanç özeti ve ayarlanabilir parametreleri.
   - `Initial State`: Başlangıç konumları ve hızlı ön ayar butonları.
   - `Forces`: Arabaya ve çubuk uçlarına uygulanabilen manuel kuvvet ve darbe bozucuları.

3. **Sağ Üst Alan — 2D Sarkaç Görselleştiricisi:**
   - Ray, araba, alt çubuk (mavi/cyan), üst çubuk (turuncu/amber), bozucu kuvvet oku (kırmızı) ve sol üst köşede canlı telemetri kutusu yer alır.
   - Rayın (`0.0m`) hemen altında **Denge Durumu LED Göstergesi (`NOT BALANCED` / `BALANCED`)** bulunur.

4. **Sağ Alt Alan — Gerçek Zamanlı Telemetri Grafikleri (3 Grafik) ve Alt Durum Çubuğu:**
   - Üstten alta sırasıyla `Cart Position x(t)`, `Pendulum Angles θ₁(t), θ₂(t)` ve `Cart Input / Link Disturbance [N]` grafikleri yer alır.
   - En alttaki durum çubuğunda `⏸ PAUSED / ▶ RUNNING` rozeti, sistem bilgi/hata mesajları ve anlık $t, x, \theta_1, \theta_2, u$ değerleri gösterilir.

> **İpucu:** Arayüzdeki herhangi bir **`?`** simgesinin üzerine fare ile geldiğinizde ilgili ayarın ne işe yaradığını ve geçerli aralığını görebilirsiniz.

---

## 4. Parametreler Ne İşe Yarar?

### 4.1. Fizik Modelleri (`Plant` Seçimi)
- **`Model 1: Euler–Lagrange`:** Enerji (Lagrange) türetimiyle elde edilen 3×3 simetrik kütle matrisi formülasyonu.
- **`Model 2: Newton–Euler`:** Her çubuk için kütle merkezi (COM) kuvvet ve moment dengeleriyle eklem reaksiyonlarını eleyen bağımsız türetim.

İki model aynı fiziksel parametreleri paylaşır ve aynı hareketi üretmelidir; model değiştirildiğinde mevcut parametre değerleri korunur.

### 4.2. Fiziksel Sistem Parametreleri (`Plant` Sekmesi)

| Kategori | Parametre | Sembol | Birim | Varsayılan | Aralık | Açıklama |
|---|---|---|---|---:|---|---|
| **Masses** | Cart Mass | $M$ | kg | `1.5` | `0.1 – 10` | Arabanın kütlesi. Arttıkça aynı ivme için daha büyük kuvvet gerekir. |
| **Masses** | Lower Link Mass | $m_1$ | kg | `0.5` | `0.01 – 2` | Alt çubuğun kütlesi. |
| **Masses** | Upper Link Mass | $m_2$ | kg | `0.75` | `0.01 – 2` | Üst çubuğun kütlesi. Alt çubuğa da ek yük bindirir. |
| **Geometry** | Lower Link Length | $L_1$ | m | `0.5` | `0.05 – 1.5` | Alt çubuğun toplam uzunluğu (2D çizim anında güncellenir). |
| **Geometry** | Upper Link Length | $L_2$ | m | `0.75` | `0.05 – 1.5` | Üst çubuğun toplam uzunluğu (2D çizim anında güncellenir). |
| **Geometry** | Lower Link COM Distance | $l_1$ | m | `0.25` | `0.001 – L₁` | Araba ekleminden alt çubuğun kütle merkezine mesafe ($l_1 \le L_1$). |
| **Geometry** | Upper Link COM Distance | $l_2$ | m | `0.375` | `0.001 – L₂` | Ara eklemden üst çubuğun kütle merkezine mesafe ($l_2 \le L_2$). |
| **Inertias** | Lower Link COM Inertia | $J_1$ | kg·m² | `0.010417` | `1e-6 – 1` | Alt çubuğun kendi kütle merkezine göre atalet momenti (homojen çubukta $m_1 L_1^2 / 12$). |
| **Inertias** | Upper Link COM Inertia | $J_2$ | kg·m² | `0.035156` | `1e-6 – 1` | Üst çubuğun kendi kütle merkezine göre atalet momenti (homojen çubukta $m_2 L_2^2 / 12$). |
| **Environment** | Gravity | $g$ | m/s² | `9.81` | `0 – 20` | Yerçekimi ivmesi. Arttıkça dik konumdan devrilme hızlanır. |
| **Damping & Friction** | Cart Viscous Damping | $b$ | N·s/m | `0` | `0 – 5` | Araba ray sürtünmesi ($-b\dot{x}$). `0` = sürtünmesiz. |
| **Damping & Friction** | Cart / Lower Joint Damping | $c_1$ | N·m·s/rad | `0` | `0 – 0.5` | Alt eklem dönme sürtünmesi ($-c_1\dot{\theta}_1$). |
| **Damping & Friction** | Lower / Upper Joint Damping | $c_2$ | N·m·s/rad | `0` | `0 – 0.5` | Üst eklem göreli dönme sürtünmesi ($c_2(\dot{\theta}_2 - \dot{\theta}_1)$). |

- **`↺ Reset Parameters to Default`:** Tüm fiziksel parametreleri varsayılan değerlerine döndürür.
- **Not:** Uzunluk veya kütle değiştirildiğinde $J_1, J_2$ otomatik yeniden hesaplanmaz; bağımsız girdilerdir. Bir çubuk kısaltıldığında $l_i > L_i$ kalmaması için COM mesafesi otomatik olarak $L_i$'ye sınırlandırılır. Herhangi bir plant parametresi değiştirildiğinde seçili kontrolcü yeni modele göre güncellenir.

### 4.3. Kontrolcüler ve Parametreleri (`Controller` Sekmesi)

1. **`LQR (Linear Quadratic Regulator)` *(varsayılan)*:**
   - Dik denge noktası etrafında doğrusallaştırılmış model üzerinden Riccati denklemini çözerek optimal durum geri beslemesi ($u = -K \cdot z$) uygular. Yalnızca dik konuma yakın açılardan dengeleme yapar; aşağı sarkık konumdan kaldıramaz.
   - **Parametreler:** Durum maliyet ağırlıkları ($Q_x, Q_{\theta_1}, Q_{\theta_2}, Q_{dx}, Q_{d\theta_1}, Q_{d\theta_2}$), kontrol efor ağırlığı ($R$) ve kuvvet doyumu ($u_{\max}$, varsayılan `80 N`). Büyük $Q$ ilgili hatayı daha sert bastırır; büyük $R$ daha yumuşak kuvvet üretir.

2. **`Cascade PID (Cart → Link 2 → Link 1)`:**
   - Üç iç içe PID döngüsünden oluşur: Dış döngü araba konumundan ($x$) hedef üst açı $\theta_2^*$ üretir; orta döngü üst çubuktan hedef alt açı $\theta_1^*$ üretir; iç döngü alt çubuk hatasından araba kuvvetini ($u$) hesaplar.
   - **Parametreler:** Her döngü için $K_p, K_i, K_d$ ve doyma limiti $u_{\max}$. Varsayılan $K_i$ değerleri `0`'dır; sürekli araba bozucusu altında kalıcı konum kaymasını azaltmak için $K_{i,x}$ artırılabilir.

3. **`Swing-Up Supervisor (Energy PFL → LQR)`:**
   - Aşağı sarkık (`Hanging`) konumdan kaldırma ve dik dengeleme yapan hibrit kontrolcüdür. Üç modda çalışır:
     - **`SwingUp`:** Enerji şekillendirme ile çubuklara enerji pompalar.
     - **`Capture`:** Lyapunov değeri $V < \alpha \cdot c_{\text{sat}}$ olduğunda, iç LQR'nin $T_h$ ufku boyunca yakınsayıp yakınsamayacağını öngörülü simülasyonla test eder.
     - **`Balance`:** Test başarılı olursa LQR devralır; $V > \beta \cdot c_{\text{sat}}$ veya açı $90^\circ$'yi $t_{\text{dwell}}$ süresince aşarsa yeniden `SwingUp` moduna döner.
   - **Parametreler:** $\alpha$ (`5.0`), $\beta$ (`10.0`), $T_h$ (`1.5 s`), $\rho$ (`0.3`), $t_{\text{dwell}}$ (`0.05 s`), $u_{\max}$ (`80 N`).

4. **`None (Open-Loop)`:**
   - Kontrol kuvveti her zaman $u = 0$ N'dur. Sistemin doğal dinamiğini ve çözücü davranışını incelemek için kullanılır.

- **`⚡ Auto-Calculate for Model`:** Değiştirilmiş fiziksel parametreler için seçili kontrolcüyü otomatik yeniden ayarlar.
- **`↺ Reset Defaults`:** Seçili kontrolcünün parametrelerini varsayılan değerlere döndürür.

### 4.4. Sayısal Çözücüler (`Solver`) ve Zaman Adımı (`dt [s]`)
- **`Forward Euler (1st order)`:** En basit açık yöntem; büyük `dt`'de sönümsüz salınımda yapay enerji artışı veya kararsızlık gösterebilir.
- **`Heun (2nd order)`:** 2. mertebe açık predictor–corrector yöntemi.
- **`Runge–Kutta 4 (4th order)` *(önerilen varsayılan)*:** 4. mertebe açık yöntem; `dt = 0.001 s` ile yüksek doğruluk sağlar.
- **`Backward Euler (implicit, 1st order)`:** Örtük yöntem (sönümlü Newton iterasyonu ile çözülür); kararlıdır ancak yapay sayısal sönüm ekler.
- **`dt [s]`:** Seçenekler `0.0001`, `0.0005`, `0.001` *(varsayılan)*, `0.002`, `0.005`, `0.01 s`. Kontrolcü de her fizik adımında değerlendirilir.

### 4.5. Başlangıç Durumu (`Initial State` Sekmesi)
- **Hızlı Ön Ayarlar:**
  - `Upright (0, 0)`: Tam dik kararsız denge ($\theta_1 = 0, \theta_2 = 0$).
  - `Hanging (π, π)`: Tam aşağı sarkık kararlı denge ($\theta_1 = \pi, \theta_2 = \pi$) — `Swing-Up Supervisor` için kullanılır.
  - `Perturbed`: Küçük başlangıç eğimi ($\theta_1 = +0.05\text{ rad} \approx +2.9^\circ$, $\theta_2 = -0.03\text{ rad} \approx -1.7^\circ$) — `LQR` ve `Cascade PID` testleri için idealdir.
  - `Zero All`: Tüm başlangıç konumlarını sıfırlar (`Upright` ile aynıdır).
- **Sürgüler:** $x \in [-1.8, +1.8]\text{ m}$, $\theta_1 \in [-\pi, +\pi]\text{ rad}$, $\theta_2 \in [-\pi, +\pi]\text{ rad}$. Başlangıç hızları her zaman sıfırdır.

### 4.6. Manuel Kuvvet ve Bozucu Girişleri (`Forces` Sekmesi)
- **Sürekli Araba Kuvveti:** `Cart force [N]` (`0–30 N`) sürgüsüyle büyüklüğü seçin; **`Cart ←`** veya **`Cart →`** butonlarıyla sürekli kuvvet uygulayın, **`Stop force`** ile sıfırlayın.
- **Anlık Araba Darbesi:** `Pulse duration [s]` (`0.001–5 s`) belirleyip simülasyon çalışırken **`Pulse Cart ←`** veya **`Pulse Cart →`** ile kısa süreli dikdörtgen darbe verin.
- **Çubuk Ucu Bozucu İtmesi (`Link Disturbance`):**
  - `Target`: **`LowerLinkTip`** (alt çubuğun üst ucu / ara eklem) veya **`UpperLinkTip`** (üst çubuğun serbest ucu — daha uzun moment kolu nedeniyle bastırması daha zordur).
  - Büyüklük (`0–30 N`) ve süre (`0.001–5 s`) seçip simülasyon çalışırken **`Push ←`** veya **`Push →`** ile yatay darbe uygulayın.

*(Toplam araba kuvveti — kontrolcü + manuel kuvvet — simülatörde `±100 N` ile sınırlandırılır.)*

---

## 5. Grafik Kontrolleri ve PNG Dışa Aktarma

Sağ alt bölümde üç adet canlı grafik yer alır:
1. **`CART POSITION: x(t) [m]`** (varsayılan Y aralığı `[-2.5, 2.5] m`)
2. **`PENDULUM ANGLES: θ₁(t), θ₂(t) [rad]`** (varsayılan Y aralığı `[-π, π] rad`)
3. **`CART INPUT / LINK DISTURBANCE [N]`** (varsayılan Y aralığı `[-30, 30] N`)

Tüm grafikler X ekseninde son **10 saniyelik** kayan zaman penceresini gösterir.

### Y-Ekseni Yakınlaştırma / Ölçekleme Kontrolleri
Her grafiğin sol kenarında, Y ekseninin hemen yanında o grafiğe özel üç düğme bulunur:

- **`+` (Zoom In):** Y ekseni aralığını daraltarak küçük salınımları ve detayları yakınlaştırır (her tıklamada `1.5×` yakınlaştırma).
- **`−` (Zoom Out):** Y ekseni aralığını genişletir (her tıklamada `1.5×` uzaklaştırma).
- **`Auto` (Otomatik Ölçek):**
  - **Mavi/Cyan vurguluysa:** Grafik otomatik Y ölçekleme modundadır.
  - **`+` veya `−` kullandığınızda:** Yalnızca o grafik **manuel Y moduna** geçer (`Auto` vurgusu söner). Simülasyon akarken X ekseni kaymaya devam eder ama Y ekseni seçtiğiniz aralıkta sabit kalır (`Reset` sonrası da korunur).
  - **`Auto`'ya tekrar tıkladığınızda:** Otomatik Y ölçeğine geri dönülür.

**Fare Kısayolları:**
- Sol taraftaki `+ / − / Auto` şeridi üzerinde doğrudan **fare tekerleğini** çevirerek o grafiğin Y eksenini yakınlaştırıp uzaklaştırabilirsiniz.
- Grafik alanının herhangi bir yerinde **`Shift + Fare Tekerleği`** kullanarak da yalnızca Y eksenini ölçekleyebilirsiniz.

### Grafikleri PNG Olarak Kaydetme (`Export PNG`)
1. Üst araç çubuğunun sağındaki **`Export PNG`** butonuna tıklayın (simülasyon çalışırken veya duraklatılmışken kullanılabilir).
2. Tıkladığınız andaki üç grafiğin görüntüsü — **o anki Y-ekseni yakınlaştırmalarınız ve zaman penceresiyle birlikte** — belleğe alınır ve dosya kaydetme penceresi (`SaveFileDialog`) açılır.
3. Konumu ve dosya adını seçip **Kaydet** dediğinizde üç grafik tek bir yüksek çözünürlüklü PNG (`1200 × 1084 px`) olarak kaydedilir. Başarılı kayıt bilgisi alt durum çubuğunda görünür.

---

## 6. Yeşil Denge Durumu Işığı (LED Göstergesi) Ne Anlama Gelir?

2D sarkaç görselleştiricisinde rayın (`0.0m`) hemen altında yer alan LED göstergesi, çift ters sarkacın gerçekten **kararlı dik dengeye ulaşıp ulaşmadığını** anlık olarak bildirir.

| LED Durumu | Görünüm | Anlamı |
|---|---|---|
| **Sönük Gri** | `● NOT BALANCED` | Sistem duraklatılmış, yeni sıfırlanmış, denge eşiklerinin dışında veya henüz `0.5 s` boyunca dengede kalamamıştır. |
| **Parlak Yeşil** | `● BALANCED` | Sistem çalışırken kesintisiz en az **0.5 s** boyunca tüm dik denge toleranslarını sağlamıştır. |

### Yeşil Işığın Yanması İçin Sağlanması Gereken Tüm Koşullar
Simülasyon **`▶ RUNNING`** durumundayken, kesintisiz **0.5 s** simülasyon süresi boyunca:
1. **Alt çubuk açısı:** $|\text{wrap}(\theta_1)| \le 0.035\text{ rad}$ ($\approx 2.0^\circ$)
2. **Üst çubuk açısı:** $|\text{wrap}(\theta_2)| \le 0.035\text{ rad}$ ($\approx 2.0^\circ$)
3. **Açısal hızlar:** $|\dot{\theta}_1| \le 0.15\text{ rad/s}$ ve $|\dot{\theta}_2| \le 0.15\text{ rad/s}$
4. **Araba hızı:** $|\dot{x}| \le 0.15\text{ m/s}$

- **Tam tur (Swing-Up) uyumu:** Açılar $[-\pi, +\pi]$ aralığına sarılarak değerlendirilir; yani bir çubuk tam tur dönüp $\theta = \pm 2\pi$ konumunda dik durduğunda da denge doğru şekilde algılanır.
- **Sürekli bozucu uyumu:** Araba konumu $x = 0$ şartı aranmaz; sürekli yan kuvvet altında araba kenara kaymış halde sabitlenip çubukları dik tuttuğunda da yeşil ışık yanar.
- **Anında tepki:** Bir bozucu darbe gelip bu eşiklerden herhangi biri aşılırsa yeşil ışık **anında söner**; kontrolcü sistemi tekrar toparlayıp 0.5 s dengeyi koruduğunda yeniden yeşil yanar.

---

## 7. Adım Adım Deney Senaryoları

### Deney 1: Açık Çevrim Doğal Dinamik ve Model/Çözücü Karşılaştırması
1. Simülasyonu duraklatın (`Pause`).
2. Üst çubuktan `Controller` olarak **`None (Open-Loop)`**, `Plant` olarak **`Model 1: Euler–Lagrange`**, `Solver` olarak **`Runge–Kutta 4`**, `dt` olarak **`0.001`** seçin.
3. `Initial State` sekmesinde **`Perturbed`** butonuna tıklayın ($\theta_1 = 0.05\text{ rad}, \theta_2 = -0.03\text{ rad}$).
4. **`▶ Play`**'e basın. Çubukların kontrolsüz biçimde devrildiğini ve LED'in **`NOT BALANCED`** kaldığını gözlemleyin.
5. `Pause` yapıp **`Model 2: Newton–Euler`** seçin, **`⏮ Reset`** ve **`▶ Play`** ile aynı hareketin tekrarlandığını doğrulayın.
6. `dt = 0.005 s` seçerek `Forward Euler`, `RK4` ve `Backward Euler` arasındaki salınım genliği farkını grafiklerden inceleyin (özellikle `Angles` grafiğinde).

### Deney 2: LQR ile Dik Dengeleme, Bozucu Bastırma ve Rapor Çıktısı Alma
1. `Pause` durumunda `Controller` olarak **`LQR (Linear Quadratic Regulator)`**, `Solver` olarak **`Runge–Kutta 4`**, `dt = 0.001 s` seçin.
2. `Initial State` sekmesinde **`Perturbed`** seçip **`▶ Play`**'e basın.
3. LQR'nin her iki çubuğu hızla dik konuma getirdiğini ve 0.5 s sonra ray altındaki LED'in parlak yeşil **`BALANCED`** yandığını gözlemleyin.
4. `Angles` grafiğinin solundaki **`+`** düğmesine birkaç kez basarak (veya `Shift + Tekerlek` ile) küçük açı salınımlarını yakından inceleyin.
5. `Forces` sekmesine geçin:
   - `Link Disturbance` altında `Target = UpperLinkTip`, `Link force magnitude = 2 N`, `Link push duration = 0.1 s` bırakıp **`Push →`** butonuna basın.
   - Kırmızı bozucu okunu, LED'in anlık sönüp sistem toparlanınca yeniden yeşil **`BALANCED`** yanmasını ve `Control` grafiğindeki kuvvet tepkisini gözlemleyin.
6. Üst sağdaki **`Export PNG`** butonuna tıklayıp grafikleri raporunuz için PNG olarak kaydedin. Ardından `Angles` grafiğinde **`Auto`** butonuna basarak otomatik ölçeğe dönün.

### Deney 3: Cascade PID, İntegral Etkisi ve Fiziksel Parametre Değişimi
1. `Pause` yapıp `Controller` olarak **`Cascade PID (Cart → Link 2 → Link 1)`** seçin.
2. `Initial State` → **`Perturbed`** → **`▶ Play`** ile dengelemeyi gözlemleyin.
3. `Forces` sekmesinden `Cart force = 3 N` ayarlayıp **`Cart →`** ile sürekli araba kuvveti uygulayın. $K_{i,x} = 0$ iken arabanın kalıcı bir $x$ kaymasıyla dengeye oturduğunu (ve hızı sıfırlandığında yeşil LED'in yine yandığını) görün.
4. `Pause` yapıp `Controller` sekmesinde `Ki_x` değerini küçük bir pozitif değere (ör. `0.02`) çıkarın, `Reset` + `Play` ile kalıcı konum kaymasının nasıl azaldığını karşılaştırın.
5. `Pause` yapıp `Plant` sekmesinde üst çubuk kütlesini (`m2`) veya uzunluğunu (`L2`) değiştirin; `Controller` sekmesindeki kazançların güncellendiğini (gerekirse **`⚡ Auto-Calculate for Model`** kullanarak) ve sistemin yeni parametrelerle dengelendiğini gözlemleyin.

### Deney 4: Swing-Up Supervisor ile Aşağıdan Yukarı Kaldırma
1. `Pause` yapıp `Plant` parametrelerini **`↺ Reset Parameters to Default`** ile sıfırlayın.
2. `Controller` olarak **`Swing-Up Supervisor (Energy PFL → LQR)`** seçin.
3. `Initial State` sekmesinde **`Hanging (π, π)`** butonuna tıklayın (çubuklar aşağı sarkık konuma gelir).
4. **`▶ Play`**'e basın. `Controller` sekmesindeki özet kutusundan modun **`SwingUp → Capture → Balance`** geçişlerini ve $V/c_{\text{sat}}$ oranını takip edin.
5. Sistem dik konuma yakalanıp `0.5 s` dengeyi koruduğunda yeşil **`BALANCED`** LED'inin yandığını doğrulayın ve sonucu **`Export PNG`** ile kaydedin.

---

## 8. Sık Karşılaşılan Durumlar ve İpuçları

- **Sekmeler veya açılır menüler pasif görünüyor:** `Plant`, `Controller`, `Solver`, `dt` ve `Initial State` yalnızca simülasyon duraklatılmışken düzenlenebilir. Önce **`⏸ Pause`** butonuna basın.
- **Simülasyon kendi kendine durdu ve durum çubuğunda hata mesajı çıktı:** Çok büyük `dt` (örneğin `0.01 s` ile Forward Euler) veya çok yüksek kuvvetler sayısal taşmaya ya da Backward Euler'in yakınsayamamasına yol açabilir. `dt`'yi `0.001 s` yapıp `Runge–Kutta 4` seçin ve **`⏮ Reset`** uygulayın.
- **Grafikteki eğri çok küçük görünüyor veya ekran dışına taştı:** İlgili grafiğin solundaki **`+` / `−`** düğmeleriyle Y eksenini manuel ayarlayın; tüm veriyi tekrar sığdırmak için **`Auto`** düğmesine basın.
- **`Push` veya `Pulse Cart` butonları çalışmıyor:** Anlık darbeler yalnızca simülasyon çalışırken (`▶ RUNNING`) uygulanabilir.
