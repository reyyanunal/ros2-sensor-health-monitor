# ROS 2 Sensor Health Monitor

## Sensör Arıza Tespiti ve Güvenli Otonom Devriye Prototipi

![ROS 2](https://img.shields.io/badge/ROS%202-Humble-blue)
![Python](https://img.shields.io/badge/Python-3.10-yellow)
![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-orange)
![Gazebo](https://img.shields.io/badge/Gazebo-Fortress-orange)
![GUI](https://img.shields.io/badge/GUI-PyQt5-green)

## 1. Proje Hakkında

Bu projede, otonom bir mobil robotun LiDAR sensöründeki farklı arızaları tespit ederek hareketini güvenli biçimde sınırlandırabilmesi amaçlanmıştır. Sistem **ROS 2 Humble** üzerinde Python (`rclpy`) ile geliştirilmiştir.

Çalışma iki aşamada ilerlemiştir:

- **V1 — Sentetik prototip:** 2B PyQt kontrol istasyonu, sanal LiDAR, arıza tespiti, sonlu durum makinesi (FSM) ve otomatik testler.
- **Gazebo entegrasyonu:** Gazebo Fortress ortamından LiDAR ve odometri verilerinin alınması, P kontrolcü ile küçük bir devriye rotasının izlenmesi, sensör arızalarının enjekte edilmesi ve robotun hareketinin güvenlik durumuna göre yönetilmesi.

Bu bir **simülasyon prototipidir**; gerçek robot üzerinde doğrulanmış bir emniyet sistemi veya engelden kaçınan tam bir navigasyon çözümü değildir.

## 2. Projenin Amacı

- ROS 2 node'ları arasında modüler haberleşme kurmak.
- NORMAL, NOISE, SPIKE, FROZEN ve DROPOUT sensör senaryolarını modellemek.
- Sensör verilerini analiz ederek robotun güvenlik durumunu belirlemek.
- Arızada yavaşlama/durma ve doğrulama sonrası toparlanma davranışlarını uygulamak.
- Gazebo odometrisiyle kontrol noktaları arasında otonom hareket sağlamak.
- Robotu, LiDAR ölçümlerini ve durum değişimlerini PyQt arayüzünde izlemek.
- V1 testlerini CSV çıktısıyla kayıt altına almak.

## 3. Kullanılan Teknolojiler

| Teknoloji | Kullanım amacı |
|---|---|
| ROS 2 Humble / `rclpy` | Node'lar, topic'ler ve parametreler |
| Python 3.10 | Sensör analizi ve kontrol algoritmaları |
| Gazebo Fortress (Ignition Gazebo) | Fizik tabanlı 3B robot simülasyonu |
| `ros_gz_bridge` | Gazebo ile ROS 2 mesajlarının aktarılması |
| `sensor_msgs`, `nav_msgs`, `geometry_msgs`, `std_msgs` | LiDAR, odometri, hız ve durum mesajları |
| PyQt5 / QPainter | Görsel kontrol istasyonu |
| FSM | NORMAL / WARNING / FAULT / RECOVERY yönetimi |
| Git / GitHub, CSV | Sürüm kontrolü ve test kayıtları |

## 4. Sistem Mimarisi

### 4.1. V1 — Sentetik LiDAR prototipi

V1, dört temel node'dan oluşur: `virtual_lidar`, `fault_detector`, `safety_controller` ve `patrol_dashboard`.

```mermaid
flowchart LR
    VL[virtual_lidar] -->|/scan| FD[fault_detector]
    FD -->|/sensor_status| SC[safety_controller]
    SC -->|/robot_state ve /cmd_vel| PD[patrol_dashboard]
    VL -->|/scan| PD
    FD -->|/sensor_status| PD
    PD -. fault_mode parametresi .-> VL
```

**Gelişim aşamalarından rqt_graph görüntüleri:**

![İlk ROS 2 sistem mimarisi](docs/images/initial_architecture.png)

![V1 sistem mimarisi](docs/images/v1_architecture.png)

### 4.2. Gazebo entegrasyonu

```mermaid
flowchart LR
    G[Gazebo LiDAR + odometri] --> B[ros_gz_bridge]
    B -->|/scan_raw| FI[fault_injector]
    FI -->|/scan| GF[gazebo_fault_detector]
    GF -->|/sensor_status| SC[safety_controller]
    SC -->|/patrol_speed_limit| PC[gazebo_patrol_controller]
    B -->|/odom| PC
    PC -->|/cmd_vel| B
    GF -->|/sensor_noise| GUI[patrol_dashboard]
    SC -->|/robot_state| GUI
    B -->|/odom| GUI
    FI -->|/scan| GUI
    GUI -. fault_mode parametresi .-> FI
```

Gazebo sürümündeki ana bileşenler:

| Dosya / node | Görevi |
|---|---|
| `fault_injector.py` | Gazebo taramalarına seçilen arıza senaryosunu uygular. |
| `gazebo_fault_detector.py` | Ölçüm örüntülerinden sensör durumunu değerlendirir; yerel sapma skorunu üretir. |
| `safety_controller.py` | FSM ile robot durumunu ve hız sınırını belirler. |
| `gazebo_patrol_controller.py` | Odometriye dayalı P kontrolcüyle küçük test rotasını izler. |
| `patrol_dashboard.py` | ROS 2 verilerini ve arıza butonlarını PyQt üzerinde gösterir. |
| `launch/gazebo_patrol.launch.py` | Gazebo, köprü ve uygulama node'larını birlikte başlatır. |

**Not:** PyQt'deki rota görünümü, Gazebo dünyasının birebir haritası değildir; odometriye göre çizilen şematik bir gösterimdir. Hedef ve tur sayaçları arayüzde **tahmini** olarak belirtilmiştir.

## 5. Gazebo Kontrol İstasyonu — Ekran Görüntüleri

### Normal otonom devriye

Gazebo'daki robot ve PyQt kontrol istasyonu birlikte çalışır. Normal durumda hız sınırı **0,40 m/s**'dir.

![Normal otonom devriye](docs/images/normal_devriye.png)

### Gürültü (NOISE) — Kontrollü yavaşlama

Sensör verisindeki gürültü algılandığında FSM `WARNING` durumuna geçer ve hız sınırı **0,15 m/s** olur.

![Gürültü durumunda yavaşlama](docs/images/noise.png)

### Ani ölçüm hatası (SPIKE) — Güvenli duruş

`SPIKE` tespitinde sistem `FAULT` durumuna geçer; doğrusal ve açısal hız komutları sıfırlanır.

![SPIKE arızasında güvenli duruş](docs/images/spike.png)

## 6. ROS 2 Topic'leri

| Topic | Mesaj tipi | Görevi |
|---|---|---|
| `/scan_raw` | `sensor_msgs/msg/LaserScan` | Gazebo'dan gelen ham LiDAR verisi |
| `/scan` | `sensor_msgs/msg/LaserScan` | Arıza enjeksiyonu uygulanmış LiDAR verisi |
| `/odom` | `nav_msgs/msg/Odometry` | Robot konum ve hareket bilgisi |
| `/sensor_status` | `std_msgs/msg/String` | Sensör değerlendirme sonucu |
| `/sensor_noise` | `std_msgs/msg/Float32` | Yerel sapma metriği (analiz mümkün değilse NaN olabilir) |
| `/robot_state` | `std_msgs/msg/String` | FSM robot durumu |
| `/patrol_speed_limit` | `geometry_msgs/msg/Twist` | Güvenlik kontrolcüsünün hız sınırı |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Gazebo robotuna gönderilen hareket komutu |
| `/patrol_status` | `std_msgs/msg/String` | Devriye kontrolcüsünün durumu |

## 7. Arıza Senaryoları ve FSM

| Sensör modu | Amaç / gözlenen davranış |
|---|---|
| `NORMAL` | Sağlıklı veri akışı; normal devriye |
| `NOISE` | Gürültülü ölçümleri tespit etme; `WARNING` ve yavaşlama |
| `SPIKE` | Ani anormal ölçümleri tespit etme; `FAULT` ve durma |
| `FROZEN` | Güncellenmeyen / tekrarlanan sensör verisini tespit etme |
| `DROPOUT` | LiDAR akışının kesilmesini tespit etme |

| Robot durumu | Davranış | Hız sınırı |
|---|---|---:|
| `NORMAL` | Devriyeye devam | 0,40 m/s |
| `WARNING` | Yavaş devriye | 0,15 m/s |
| `FAULT` | Dur | 0,00 m/s |
| `RECOVERY` | Sensör durumunu doğrula, bekle | 0,00 m/s |

FSM, ciddi arızadan sonraki toparlanmada normal veriyi belirli bir süre gözlemleyerek devriyeye geri dönmeyi amaçlar.

### V1'de kullanılan örnek parametreler

V1 sentetik sensör modeli için belgelenmiş eşikler: gürültü eşiği **0,15 m**, donma kontrolü **5 tekrarlı tarama**, veri kesilmesi zaman aşımı **0,5 sn**, toparlanma doğrulaması **2 sn**. Gazebo sürümünün ölçüm analizi farklıdır; bu V1 eşiklerini Gazebo deneyleri için birebir performans garantisi olarak yorumlamamak gerekir.

## 8. Dosya Yapısı

```text
sensor_health_monitor/
├── docs/images/
│   ├── initial_architecture.png
│   ├── v1_architecture.png
│   ├── normal_devriye.png
│   ├── noise.png
│   └── spike.png
├── launch/
│   ├── patrol_system.launch.py
│   └── gazebo_patrol.launch.py
├── sensor_health_monitor/
│   ├── virtual_lidar.py
│   ├── fault_detector.py
│   ├── fault_injector.py
│   ├── gazebo_fault_detector.py
│   ├── safety_controller.py
│   ├── gazebo_patrol_controller.py
│   ├── patrol_dashboard.py
│   └── system_test.py
├── test/
├── test_results/
├── package.xml
├── setup.py
├── setup.cfg
└── README.md
```

`patrol_dashboard_backup.py` yerel yedek dosyasıdır; proje deposuna dahil edilmesi amaçlanmamıştır.

## 9. Kurulum

### Gereksinimler

- Ubuntu 22.04, ROS 2 Humble, Python 3.10
- Gazebo Fortress / Ignition Gazebo 6 (`ign gazebo`)
- `ros_gz_bridge`, `ros_gz_sim` ve ilgili ROS 2 mesaj paketleri
- `colcon`, `rosdep`, PyQt5
- Gazebo'da kullanılan **`visualize_lidar.sdf` dünyası ve ilişkili model kaynakları**

### Depoyu indirme

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/reyyanunal/ros2-sensor-health-monitor.git sensor_health_monitor
cd sensor_health_monitor
git checkout gazebo-integration
```

### Bağımlılıklar ve derleme

```bash
source /opt/ros/humble/setup.bash
sudo apt install python3-pyqt5
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select sensor_health_monitor
source install/setup.bash
```

> **Tekrar üretilebilirlik notu:** Gazebo dünya dosyası: Projede kullanılan visualize_lidar.sdf, Gazebo Fortress'in örnek dünyasından alınarak worlds/ klasörüne eklenmiştir. Launch dosyası bu dünyayı ROS 2 paketinin kurulum dizininden yükler. Simülasyondaki modellerin ve diğer kaynakların kullanılabilmesi için Gazebo Fortress ve ilgili örnek kaynakların sistemde kurulu olması gerekir.

## 10. Çalıştırma

### Gazebo + ROS 2 + PyQt (entegrasyon sürümü)

Gazebo dünyasının erişilebilir olduğu dizinden, ROS 2 workspace'i source edilmiş bir terminalde:

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch sensor_health_monitor gazebo_patrol.launch.py
```

Bu launch Gazebo simülasyonunu, ROS 2 köprüsünü, arıza enjeksiyonunu, algılayıcıyı, FSM kontrolcüsünü, devriye kontrolcüsünü ve PyQt istasyonunu başlatır. Eğer `visualize_lidar.sdf` bulunamazsa önce dünya dosyasının yolunu düzeltmek gerekir.

**Ayrı terminalde doğrulama:**

```bash
source ~/ros2_ws/install/setup.bash
ros2 node list
ros2 topic echo /robot_state --once
ros2 topic echo /patrol_speed_limit --once
```

**Komut satırından arıza oluşturma:**

```bash
ros2 param set /fault_injector fault_mode noise
ros2 param set /fault_injector fault_mode spike
ros2 param set /fault_injector fault_mode normal
```

Aynı modlar PyQt kontrol istasyonundaki butonlardan da seçilebilir.

### V1 — Sentetik 2B prototip

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch sensor_health_monitor patrol_system.launch.py
```

V1'de arıza modu `/virtual_lidar` üzerinden değiştirilir:

```bash
ros2 param set /virtual_lidar fault_mode noise
ros2 param set /virtual_lidar fault_mode normal
```

**Uyarı:** PyQt arayüz dosyası artık Gazebo verileri için güncellenmiştir. Dolayısıyla V1 launch ile önceki 2B arayüz davranışının tamamen korunacağı ayrıca doğrulanmamıştır; V1 mimarisi ve testleri geçmiş sürüm bilgisi olarak belgelenmektedir.

## 11. Doğrulama ve Test Sonuçları

### V1 otomatik testleri — 17.12.2026

V1'in otomatik test dosyası `system_test.py`, senaryo değiştirip ROS 2 durumlarını ve hız komutlarını denetler. Kaydedilen CSV sonucunda **7 testin 7'si PASS** olmuştur.

| Test | Gözlenen tepki süresi | Sonuç |
|---|---:|---|
| Normal çalışma | 99,67 ms | PASS |
| Gürültü tespiti ve yavaşlama | 200,17 ms | PASS |
| Ani sıçrama ve duruş | 201,95 ms | PASS |
| Sensör donması | 598,29 ms | PASS |
| Veri kesilmesi | 503,85 ms | PASS |
| Toparlanma durumuna geçiş | 198,10 ms | PASS |
| Normal hıza dönüş | 1997,93 ms | PASS |

[Test sonuçları (CSV)](test_results/system_test_20261217_152143.csv)

Süreler yalnızca algoritma çalışma süresini değil, test komutundan beklenen durumun gözlenmesine kadar geçen süreyi içerir. Bunlar **tek bir otomatik test çalıştırmasının** sonuçlarıdır.

### Gazebo entegrasyonu — manuel fonksiyon testleri

- Gazebo'dan `/scan_raw` ve `/odom` verileri alındı.
- Otonom devriye kontrolcüsü 4 kontrol noktalı küçük test rotasında **en az 3 tam tur** tamamladı.
- `NOISE` sırasında `WARNING` ve **0,15 m/s** sınırı gözlendi.
- `SPIKE` sırasında `FAULT`, `STOPPED` ve sıfır hız komutu gözlendi.
- `NORMAL` durumuna dönüşte hareketin yeniden başlaması gözlendi.
- PyQt arayüzü Gazebo ile aynı launch komutuyla başlatılıp durum değişimlerini gösterdi.

**Bu Gazebo doğrulamaları manuel gözleme dayalıdır; V1'deki 7/7 CSV testi Gazebo sürümünün otomatik test sonucu olarak sunulmamaktadır.**

## 12. Bilinen Sınırlamalar

- 3B Gazebo ortamı hazır bir örnek dünyadır; özgün endüstriyel tesis veya gerçek görev sahası değildir.
- Devriye kontrolcüsü P tabanlı ve küçük bir göreli rota kullanır; **engelden kaçınma, SLAM ve Nav2 yoktur**.
- PyQt'deki hedef ve tur sayısı Gazebo kontrolcüsünden doğrudan alınan kesin bilgiler değil, **tahminlerdir**.
- Gazebo LiDAR'ında çok sayıda `inf` değer oluşabilir. Yerel gürültü analizi için yeterli geçerli komşu ölçüm bulunmadığında mevcut prototip bunu bazı koşullarda `NORMAL` kabul eder ve metrik `NaN` kalabilir. **Bu karar gerçek robotta güvenli hareket izni sayılmamalıdır.** Sensörün çalışması ile çevrenin güvenle algılanabilmesi ayrı ele alınmalıdır.
- Gerçek donanım, gerçek engel güvenliği ve çoklu tekrarlarla istatistiksel performans analizi yapılmamıştır.
- Gazebo dünya dosyasının ve bağlı model kaynaklarının depoyla birlikte dağıtımı henüz netleştirilmelidir.

## 13. Gelecekteki Geliştirmeler

- Sensör sağlığı ve çevresel algılama yeterliliği için ayrı güvenlik durumları.
- Gerçek engel algılama / engelden kaçınma ve daha kapsamlı navigasyon.
- Devriye hedeflerini ve tur sayısını doğrudan kontrolcüden PyQt'ye aktarma.
- Gazebo sürümüne özel otomatik entegrasyon testleri ve tekrarlı performans ölçümü.
- Dünya dosyası ve modelleri depoya ekleyerek tek komutla yeniden kurulabilir simülasyon oluşturma.

## 14. Sürüm Geçmişi

### V1.0.0 — 17 Aralık 2026

- Sentetik LiDAR, arıza enjeksiyonu ve bağımsız arıza analizi.
- FSM tabanlı güvenlik yönetimi ve 2B PyQt kontrol istasyonu.
- ROS 2 launch entegrasyonu, 7 otomatik test ve CSV raporu.

### Gazebo entegrasyonu — `gazebo-integration` dalı

- Gazebo Fortress ve `ros_gz_bridge` bağlantısı.
- Gazebo LiDAR'ı, odometri ve yerel sapma tabanlı arıza değerlendirmesi.
- P kontrolcü ile 4 noktalı otonom devriye.
- Gürültüde hız düşürme; ciddi arızada durma; normale dönüşte devriyeye devam etme.
- Gazebo ile birlikte çalışan PyQt kontrol istasyonu ve tek launch dosyası.

## Geliştirici

**Reyyan Ünal**
Konya Teknik Üniversitesi — Yazılım Mühendisliği

Bu proje ROS 2 ve otonom robotik sistemler üzerine uygulamalı öğrenme ve geliştirme çalışması olarak, **yapay zekâ destekli bir geliştirme süreciyle** hazırlanmıştır.
