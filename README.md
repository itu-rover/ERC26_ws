# ERC26_ws Simülasyon ve Otonom Sürüş Kullanım Kılavuzu

Bu dosya, ERC Rover platformunun simülasyon ortamında nasıl başlatılacağını ve otonom görevlerin hangi sırayla çalıştırılması gerektiğini açıklamaktadır.

## 1. Simülasyonun Başlatılması

Gazebo ortamında Mars Yard veya diğer simülasyon dünyalarını başlatmak için aşağıdaki komutu kullanın:

```bash
roslaunch leo_gazebo leo_marsyard2022_world.launch
```
*(İhtiyaca göre `leo_marsyard2020_world.launch` veya `leo_marsyard2021_world.launch` da kullanılabilir.)*

## 2. Otonom Sürüş İçin Gerekli Node'ların Çalıştırılma Sırası

Otonom navigasyon ve arama görevi (Spiral Search) için ilgili paketlerin **sırasıyla** çalıştırılması kritik önem taşır. Lütfen her adımın tam olarak çalıştığından emin olduktan sonra diğerine geçin.

### Adım 1: Odometri ve Lokalizasyon (TF Yayınları)
Robotun simülasyondaki konumunu hesaplamak ve `/odom -> base_link` TF transformlarını oluşturmak için lokalizasyon (odom) launch dosyasını başlatın:
```bash
roslaunch rover23_localization erc.launch
```

### Adım 2: Move Base ve Navigasyon (Planlama)
Global statik harita ve yerel rolling costmap (engel algılama ve rota planlama) için navigasyon node'unu başlatın:
```bash
roslaunch locomove_base locomove_sim.launch
```
*(Gerçek araçta çalıştırırken `locomove_sim.launch` yerine normal `locomove.launch` kullanılır.)*

### Adım 3: GPS Hedef Yöneticisi (GPS Goal Controller)
Robota gidilecek olan enlem/boylam bilgisini vermek için aşağıdaki script'i çalıştırın. Bu script robot hedefe ulaştığında otonom arama (spiral) evresini tetikleyecektir:
```bash
rosrun gps_goal_26 gps_goal_controller.py --lat <HEDEF_LAT> --long <HEDEF_LON> --aruco 1
```
*(Buradaki `--lat` ve `--long` parametrelerine test etmek istediğiniz koordinatları girmelisiniz.)*

### Adım 4: Görev ve Davranış Yöneticisi (Behavior Tree - Spiral Search)
Son olarak yüksek seviyeli görev denetleyicisini (spiral arama vb. algoritmaları) çalıştırın:
```bash
rosrun auto_nav_26 spiral_search.py
```
*Not: Bu script tek başına hiçbir aksiyon almaz. Çalışması için önceki adımlardaki node'lara ve GPS Goal Controller'ın hedefe vardığında atacağı `/spiral_start` sinyaline ihtiyaç duyar.*

---

## 3. Gerçek Araçta Otonom Sürüş İçin Çalıştırılma Sırası

Gerçek rover üzerinde çalışırken, simülasyondan farklı olarak sensörleri (Lidar, SBG-GPS) donanımsal olarak başlatmanız ve simülasyon (sim) takısı içermeyen ana `launch` dosyalarını kullanmanız gerekir.

### Adım 0: Sensörler ve Donanım Sürücüleri
Lokalizasyonun düzgün çalışabilmesi için Lidar ve GPS (SBG) düğümlerinin ayağa kaldırılması gerekir. Aynı şekilde sürüş (motor) kontrol sisteminin de açık olması beklenir:
```bash
roslaunch rover26_control control.launch
```


### Adım 1: Odometri ve Lokalizasyon (TF Yayınları)
Gerçek sensör verilerini işleyip (EKF / LIO-SAM vb. yardımıyla) konumu belirlemek için lokalizasyon node'unu başlatın:
```bash
roslaunch rover23_localization odom.launch
```

### Adım 2: Move Base ve Navigasyon (Planlama)
Global statik harita ve yerel engel kaçınma süreçleri için gerçek araç navigasyon paketini başlatın:
```bash
roslaunch locomove_base locomove.launch
```

### Adım 3: Görev ve Davranış Yöneticisi (Behavior Tree - Spiral Search)
İlk hedefi verdikten ve robot hedefe ulaştıktan sonra otomatik aramanın başlaması için görev ağacını çalıştırın:
```bash
rosrun auto_nav_26 spiral_search.py --x <X_COORDINATE> --y <Y_COORDINATE>
```

---

## Ekstra: Manuel Test (GPS Evresini Atlamak)

Eğer robotun bir GPS hedefine gitmesini beklemeden doğrudan spiral arama algoritmasını test etmek isterseniz, Adım 1 ve Adım 2'yi uyguladıktan sonra doğrudan Adım 4'teki Behavior Tree'yi başlatabilirsiniz:

```bash
rosrun auto_nav_26 spiral_search.py
```

Ardından `gps_goal_controller`ın atması gereken başlangıç tetikleyicisini (trigger) manuel olarak terminalden simüle edin:
```bash
rostopic pub -1 /spiral_start std_msgs/Float32 "data: 1.0"
```
Bu sayede robot doğrudan bulunduğu konumdan itibaren spiral çizmeye ve keşfe başlayacaktır.
