# ROS 2 Sensor Health Monitor

## Sensör Arızalarına Karşı Dayanıklı Otonom Devriye Robotu

![ROS 2](https://img.shields.io/badge/ROS%202-Humble-blue)
![Python](https://img.shields.io/badge/Python-3.10-yellow)
![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-orange)
![PyQt5](https://img.shields.io/badge/GUI-PyQt5-green)
![Version](https://img.shields.io/badge/Version-1.0.0-blue)

## 1. Proje Hakkında

Bu proje, otonom mobil robotlarda meydana gelebilecek sensör
arızalarının tespit edilmesi ve robotun bu arızalara karşı
uygun davranışlar göstermesi amacıyla geliştirilmiştir.

Robot, endüstriyel bir tesis çevresinde belirlenen kontrol
noktaları arasında otonom olarak devriye gezmektedir.

Görev sırasında sanal LiDAR sensöründen gelen ölçümler
bağımsız bir ROS 2 node'u tarafından analiz edilmektedir.
Sensör arızası tespit edildiğinde robot, arızanın türüne
göre hızını azaltmakta veya tamamen durmaktadır.

Sensör tekrar sağlıklı çalışmaya başladığında robot,
belirli bir doğrulama süresinin ardından devriye görevine
kaldığı yerden devam etmektedir.

Projenin mevcut sürümü fiziksel donanım gerektirmeyen,
iki boyutlu bir simülasyon prototipidir.

## 2. Projenin Amacı

- ROS 2 üzerinde modüler bir otonom robot yazılımı geliştirmek.
- Farklı sensör arızalarını simüle etmek.
- Sensör verilerini bağımsız olarak analiz etmek.
- Arıza durumlarında robotun hareketini kontrol etmek.
- Kontrollü toparlanma mekanizması oluşturmak.
- Robotun durumunu grafiksel bir arayüz üzerinden izlemek.
- Sistem davranışlarını otomatik testlerle doğrulamak.

## 3. Kullanılan Teknolojiler

| Teknoloji | Kullanım Amacı |
|---|---|
| ROS 2 Humble | Node'lar arası haberleşme |
| Python 3.10 | Algoritmalar ve uygulama geliştirme |
| rclpy | ROS 2 Python istemci kütüphanesi |
| PyQt5 | Grafiksel kontrol istasyonu |
| QPainter | Harita, robot ve LiDAR çizimleri |
| FSM | Robot durum yönetimi |
| Git ve GitHub | Sürüm kontrolü |
| CSV | Test sonuçlarının kaydedilmesi |

## 4. Sistem Mimarisi

Sistem dört temel ROS 2 node'undan oluşmaktadır.

```mermaid
flowchart LR
    A[Virtual LiDAR] -->|/scan| B[Fault Detector]
    B -->|/sensor_status| C[Safety Controller]
    C -->|/cmd_vel| D[Patrol Dashboard]
    C -->|/robot_state| D
    A -->|/scan| D
    B -->|/sensor_status| D
    D -. Parametre servisi .-> A
```
### Sistem Mimarisinin Gelişim Süreci

#### İlk Aşama – Sensör ve Arıza Tespiti

Projenin ilk aşamasında sanal LiDAR sensörü ile bağımsız
arıza tespit node'u arasında ROS 2 haberleşmesi kuruldu.
Sensör ölçümleri ve farklı arıza senaryoları test edildi.

![İlk ROS 2 sistem mimarisi](docs/images/initial_architecture.png)

#### V1.0 – Bütünleşik Sistem Mimarisi

Güvenli mod yönetimi ve grafiksel kontrol istasyonunun
eklenmesiyle sistem dört bağımsız ROS 2 node'undan
oluşan bir mimariye dönüştürüldü.

Aşağıdaki rqt_graph çıktısı node'lar arasındaki
haberleşme yapısını göstermektedir.

![V1.0 ROS 2 sistem mimarisi](docs/images/v1_architecture.png)
### 4.1. Virtual LiDAR

`virtual_lidar.py`

Sanal LiDAR ölçümlerini üretir ve `/scan` topic'i
üzerinden yayınlar.

- 360 derece tarama
- 360 mesafe ölçümü
- 10 Hz yayın frekansı
- 0.12 m minimum ölçüm mesafesi
- 3.5 m maksimum ölçüm mesafesi
- Dinamik arıza modu değiştirme

### 4.2. Fault Detector

`fault_detector.py`

LiDAR verilerini analiz ederek sensörün çalışma
durumunu belirler.

Arıza tespit işlemleri sensörün seçili arıza
parametresinden bağımsız olarak gerçekleştirilir.

Kullanılan yöntemler:

- Ölçüm sınırı kontrolü
- Standart sapma hesabı
- Ardışık taramaların karşılaştırılması
- Veri zaman aşımı kontrolü

### 4.3. Safety Controller

`safety_controller.py`

Sensör durumuna göre robotun hareket hızını belirler.

Sonlu durum makinesi (FSM) kullanılarak robotun
normal çalışma, uyarı, arıza ve toparlanma durumları
yönetilmektedir.

Ayrıca sensör durum mesajlarının kesilmesine karşı
zaman aşımı kontrolü bulunmaktadır.

### 4.4. Patrol Dashboard

`patrol_dashboard.py`

PyQt5 ile geliştirilen grafiksel kontrol istasyonudur.

Arayüz özellikleri:

- İki boyutlu devriye haritası
- Canlı LiDAR verilerinin görselleştirilmesi
- Otonom kontrol noktası takibi
- Anlık hız ve robot durumu
- Tamamlanan devriye turu sayısı
- Etkileşimli sensör arıza butonları
- Olay günlüğü
- Kontrol bağlantısı kaybında hareketin durdurulması

## 5. ROS 2 Haberleşme Yapısı

| Topic | Mesaj Tipi | Açıklama |
|---|---|---|
| `/scan` | sensor_msgs/msg/LaserScan | LiDAR ölçümleri |
| `/sensor_status` | std_msgs/msg/String | Sensör sağlık durumu |
| `/cmd_vel` | geometry_msgs/msg/Twist | Robot hız komutu |
| `/robot_state` | std_msgs/msg/String | Robot çalışma durumu |

Sensörün arıza modu, ROS 2 parametre servisi
kullanılarak çalışma sırasında değiştirilebilmektedir.

## 6. Sensör Arıza Senaryoları

| Mod | Açıklama | Tespit Yöntemi |
|---|---|---|
| NORMAL | Sağlıklı sensör ölçümleri | Normal veri kontrolü |
| NOISE | Yüksek ölçüm gürültüsü | Standart sapma |
| SPIKE | Ölçüm sınırı dışındaki değerler | Mesafe sınırı kontrolü |
| FROZEN | Güncellenmeyen tarama verileri | Ardışık tarama karşılaştırması |
| DROPOUT | Sensör verisinin kesilmesi | Zaman aşımı |

### Arıza Tespit Parametreleri

| Parametre | Değer |
|---|---:|
| Gürültü eşiği | 0.15 m |
| Sensör donması eşiği | 5 aynı tarama |
| Veri kesilmesi zaman aşımı | 0.5 saniye |
| Toparlanma süresi | 2 saniye |

Bu eşik değerleri mevcut sentetik sensör modeline
göre belirlenmiştir.

## 7. Robot Durum Yönetimi

| Robot Durumu | Davranış | Hız |
|---|---|---:|
| NORMAL | Devriye görevine devam eder | 0.40 m/s |
| WARNING | Kontrollü şekilde yavaşlar | 0.15 m/s |
| FAULT | Hareketini durdurur | 0.00 m/s |
| RECOVERY | Sensör sağlığını doğrular | 0.00 m/s |

Robot, ciddi bir sensör arızasından sonra tek bir
normal ölçüm aldığında hemen harekete geçmez.

Sensörün iki saniye boyunca normal durumda kalması
beklenir. Doğrulama tamamlandığında robot aynı
hedef noktasına doğru hareketine devam eder.

## 8. Proje Dosya Yapısı

```text
sensor_health_monitor/
├── launch/
│   └── patrol_system.launch.py
├── sensor_health_monitor/
│   ├── __init__.py
│   ├── virtual_lidar.py
│   ├── fault_detector.py
│   ├── safety_controller.py
│   ├── patrol_dashboard.py
│   └── system_test.py
├── resource/
├── test/
├── test_results/
├── .gitignore
├── package.xml
├── setup.cfg
├── setup.py
└── README.md
```

## 9. Kurulum

### Gereksinimler

- Ubuntu 22.04
- ROS 2 Humble
- Python 3
- colcon
- PyQt5
- Git

### Projenin İndirilmesi

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

git clone https://github.com/reyyanunal/ros2-sensor-health-monitor.git
```

### Bağımlılıkların Kurulması

```bash
source /opt/ros/humble/setup.bash

sudo apt install python3-pyqt5

cd ~/ros2_ws

rosdep install --from-paths src --ignore-src -r -y
```

### Paketin Derlenmesi

```bash
cd ~/ros2_ws

colcon build --packages-select sensor_health_monitor

source install/setup.bash
```

## 10. Sistemin Çalıştırılması

Tüm node'lar tek bir launch dosyası ile başlatılabilir.

```bash
source ~/ros2_ws/install/setup.bash

ros2 launch sensor_health_monitor patrol_system.launch.py
```

Açılan kontrol istasyonundaki arıza butonları
kullanılarak farklı sensör arızaları test edilebilir.

ROS 2 üzerinden manuel olarak arıza oluşturmak için:

```bash
ros2 param set /virtual_lidar fault_mode noise
```

Sensörü normal duruma döndürmek için:

```bash
ros2 param set /virtual_lidar fault_mode normal
```

## 11. Otomatik Sistem Testleri

Sistem davranışlarının doğrulanması için bağımsız bir
otomatik test node'u geliştirilmiştir.

Test sistemi, sensör arıza modlarını sırayla değiştirir
ve ROS 2 üzerinden yayınlanan sensör durumunu, robot
durumunu ve hız komutlarını kontrol eder.

Ana sistem çalışırken yeni bir terminalde:

```bash
source ~/ros2_ws/install/setup.bash

cd ~/ros2_ws/src/ros2-sensor-health-monitor

python3 sensor_health_monitor/system_test.py
```

Test sonuçları otomatik olarak `test_results/`
klasörüne CSV formatında kaydedilmektedir.

### İlk Sistem Testi Sonuçları

Test tarihi: 17.12.2026

| Test | Tepki Süresi | Sonuç |
|---|---:|---|
| Normal çalışma | 99.67 ms | PASS |
| Gürültü tespiti ve yavaşlama | 200.17 ms | PASS |
| Ani sıçrama ve duruş | 201.95 ms | PASS |
| Sensör donması | 598.29 ms | PASS |
| Veri kesilmesi | 503.85 ms | PASS |
| Toparlanma durumuna geçiş | 198.10 ms | PASS |
| Normal hıza dönüş | 1997.93 ms | PASS |

- Toplam test: 7
- Başarılı test: 7
- Başarısız test: 0

Bu sonuçlar tek bir otomatik test çalıştırmasından
elde edilmiştir.

Ölçülen süreler yalnızca algoritmanın işlem süresi
değil, test komutunun gönderilmesi ile beklenen
sistem davranışının gözlemlenmesi arasındaki süredir.
Son test, RECOVERY durumu gözlemlendikten sonraki
normal çalışma durumuna geçiş süresini ölçmektedir.

[Test sonuçları (CSV)](test_results/system_test_20261217_152143.csv)

## 12. Mevcut Sınırlılıklar

- LiDAR verileri sentetik olarak üretilmektedir.
- Sensör ölçümleri henüz ortam geometrisine bağlı değildir.
- Robot önceden belirlenmiş kontrol noktalarını takip etmektedir.
- Fizik tabanlı hareket ve çarpışma simülasyonu bulunmamaktadır.
- Gürültü tespit algoritması mevcut sanal sensör modeline
  göre tasarlanmıştır.
- Gerçek donanım üzerinde test gerçekleştirilmemiştir.

## 13. Gelecekteki Geliştirmeler

- Ortam geometrisine bağlı LiDAR ölçümleri
- Gazebo simülasyon entegrasyonu
- Odometri verilerinin kullanılması
- Geliştirilmiş sensör arıza tespit algoritmaları
- Canlı sensör veri grafikleri
- Tekrarlı deneyler ve performans analizi
- Geliştirilmiş otonom hareket kontrolü

## 14. Sürüm Geçmişi

### V1.0.0

- Modüler ROS 2 sistem mimarisi
- Sanal LiDAR ve arıza simülasyonu
- Bağımsız arıza tespit algoritması
- FSM ve güvenli mod yönetimi
- Otonom devriye simülasyonu
- Etkileşimli PyQt5 kontrol istasyonu
- Launch entegrasyonu
- Otomatik sistem testleri ve CSV raporlama

## Geliştirici

**Reyyan Ünal**

Konya Teknik Üniversitesi - Yazılım Mühendisliği

Bu proje ROS 2 ve otonom robotik sistemler üzerine
uygulamalı öğrenme ve geliştirme çalışması olarak,
yapay zekâ destekli bir geliştirme süreciyle hazırlanmıştır.