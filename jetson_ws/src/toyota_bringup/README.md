# Toyota bringup: Zenoh

`jetson.launch.py` dan `zedbox.launch.py` menjalankan satu proses
`zenoh-bridge-ros2dds` melalui `zenoh.launch.py`. Executable bridge harus sudah
terpasang dan tersedia di `PATH` pada masing-masing perangkat.

## Build dan jalankan

Jalankan pada masing-masing perangkat setelah environment ROS 2 disource:

```bash
cd ~/jetson_ws  # Sesuaikan dengan lokasi workspace pada perangkat.
colcon build --packages-select toyota_bringup --symlink-install
source install/setup.bash
```

Direktori `config/` ikut diinstall ke share package. Default launch:

```bash
# Jetson: listen tcp/0.0.0.0:7447 pada semua interface lokal.
ros2 launch toyota_bringup jetson.launch.py

# ZED Box: connect tcp/192.168.100.102:7447 (alamat Jetson).
ros2 launch toyota_bringup zedbox.launch.py
```

## Argumen launch

Kedua launch menyediakan argumen berikut, termasuk argumen dari launch Zenoh:

| Argumen | Default | Fungsi |
| --- | --- | --- |
| `use_zenoh` | `true` | Menjalankan bridge; `false` untuk kamera saja. |
| `zenoh_config` | Config Jetson atau ZED Box dari share package | Memilih file konfigurasi bridge. |
| `zenoh_connect` | Kosong | Menimpa daftar connect endpoint dengan satu endpoint. |
| `zenoh_listen` | Kosong | Menimpa daftar listen endpoint dengan satu endpoint. |

Argumen endpoint kosong mempertahankan nilai dari JSON5. Override berlaku pada
proses yang dijalankan dan tidak mengubah file. Gunakan endpoint lengkap
`tcp/<ip-atau-hostname>:<port>`; `0.0.0.0` digunakan untuk listen, sedangkan
connect memakai alamat perangkat tujuan yang dapat dijangkau.

```bash
ros2 launch toyota_bringup jetson.launch.py zenoh_listen:=tcp/192.168.100.102:7447
ros2 launch toyota_bringup zedbox.launch.py zenoh_connect:=tcp/192.168.100.103:7447
ros2 launch toyota_bringup zedbox.launch.py zenoh_config:=/home/user/config/zenoh_zedbox.json5
ros2 launch toyota_bringup jetson.launch.py use_zenoh:=false
ros2 launch toyota_bringup zedbox.launch.py --show-args
```

## Mengatur publisher dan subscriber

Ubah `plugins.ros2dds.allow` di file JSON5, bukan di kode launch:

- `config/zenoh_zedbox.json5`: `publishers` memilih publisher ROS lokal ZED Box
  yang datanya boleh dikirim melalui Zenoh.
- `config/zenoh_jetson.json5`: `subscribers` memilih subscriber ROS lokal Jetson
  yang boleh menerima data melalui Zenoh.

Default mengizinkan point cloud dari ketiga kamera, RGB dan kalibrasi RealSense,
serta transform statis rig dan sensor:

```text
/zed_01/zed_node/point_cloud/cloud_registered
/zed_02/zed_node/point_cloud/cloud_registered
/realsense/depth/color/points
/realsense/color/image_raw
/realsense/color/camera_info
/tf_static
```

Daftar berisi regex nama topic lengkap. Untuk topic tambahan, tambahkan pola
pada publisher di perangkat sumber dan subscriber di perangkat penerima.
Untuk arah sebaliknya, isi publisher Jetson dan subscriber ZED Box.
Dalam `allow`, daftar kosong atau jenis interface yang tidak dicantumkan berarti
tidak diizinkan. TF statis diizinkan; TF dinamis (`/tf`), service, dan action
belum diizinkan oleh default ini.

Filter tidak membuat publisher atau subscriber aplikasi. Consumer di Jetson
tetap perlu subscribe ke topic yang sesuai. Contohnya, default
`obstacle_detection.launch.py` masih menggunakan `/zed/zed_node/...`; untuk
mengolah kamera pertama, pilih input dan frame-nya secara eksplisit:

```bash
ros2 launch toyota_bringup obstacle_detection.launch.py \
  input_topic:=/zed_01/zed_node/point_cloud/cloud_registered \
  crop_frame:=base_link
```

Jika memakai `base_link`, pastikan transform dari frame point cloud ke
`base_link` tersedia di Jetson. Default bridge sudah mengizinkan `/tf_static`
dari ZED Box. Verifikasi nama topic dan frame aktual pada perangkat. Konfigurasi
DDS lokal bridge dan node ROS juga harus sesuai agar keduanya saling menemukan.

```bash
ros2 topic list
ros2 topic info /zed_01/zed_node/point_cloud/cloud_registered --verbose
```

IP default dan kebijakan routing yang menetap disimpan di JSON5. Gunakan
argumen launch untuk override saat menjalankan; konfigurasi dibaca saat startup
dan perubahan membutuhkan restart bridge.

## Profil streaming 1080p/720p pada 30 FPS

`zedbox.launch.py` memuat dua file ROS parameter terpisah dari JSON5 Zenoh:

- `config/zed_streaming.yaml`: override yang sama untuk ZED 1 dan ZED 2.
- `config/realsense_streaming.yaml`: profil D455 dan filter point cloud.

| Stream | Target | Pengaturan kualitas |
| --- | --- | --- |
| ZED 1 dan ZED 2 | Grab, publikasi gambar/depth, dan PCL 30 Hz | Grab HD1080 1920x1080, depth NEURAL_LIGHT, PCL COMPACT 448x256. |
| RealSense PCL | Depth 720p/30 FPS, PCL mengikuti depth | Depth 1280x720 dengan decimation 2; grid PCL sekitar 640x360 sebelum pembuangan titik invalid. |
| RealSense RGB | 720p/30 FPS | RGB8 1280x720, dikirim terpisah dari PCL. |

ZED X mendukung HD1080 pada 30 FPS. Mode ini melakukan crop vertikal dari
sensor 1920x1200 sehingga cakupan vertikal berkurang. Wrapper dalam repo ini
mendukung HD1200, HD1080, SVGA dan AUTO untuk ZED X, bukan HD720 sebagai mode
grab native. Karena itu ZED memakai 1080p dan D455 memakai 720p. D455 tidak
menyediakan profil depth 1080p.

Resolusi capture dan resolusi PCL berbeda. ZED PCL tetap diperkecil: pada versi
wrapper dalam repo ini COMPACT adalah 448x256, bukan 1920x1080. Dibanding profil
60 FPS sebelumnya (SVGA, REDUCED 224x128), profil baru mempunyai 4x jumlah titik
per cloud dengan frekuensi setengahnya. Objek kecil masih lebih sulit dibedakan
dibanding cloud resolusi penuh. NEURAL_LIGHT mengikuti mode depth default repo.

RealSense sekarang meminta depth dan RGB 1280x720x30. Dibanding profil sebelumnya
424x240x60, jumlah piksel tiap frame meningkat sekitar 9x, sedangkan frekuensi
menjadi setengahnya. Decimation tetap mengurangi jumlah sampel depth menjadi
seperempat (640x360); RGB tetap 1280x720. Detail lebih tinggi, tetapi pembaruan
gerakan menjadi lebih lambat. Field XYZ RealSense dikirim tanpa warna
untuk menghemat bandwidth. Gambar RGB dan CameraInfo tersedia sebagai stream
terpisah; ini bukan pesan RGBD tersinkron atau PCL berwarna. Untuk memetakan RGB
ke XYZ, consumer tetap perlu memakai timestamp, kalibrasi, dan extrinsic sensor;
indeks titik cloud tidak langsung sama dengan indeks piksel RGB.

Nama `pointcloud__neon_.*` dipertahankan dari konfigurasi perangkat ARM64
sebelumnya. Driver RealSense tidak tersedia di source workspace ini. Jika hasil
`ros2 param list /realsense` menampilkan `pointcloud.*`, sesuaikan semua prefix
tersebut dalam YAML dengan nama parameter yang benar pada driver terpasang.
Periksa pula `decimation_filter.*` dan profil yang didukung:

```bash
ros2 param list /realsense
ros2 param describe /realsense depth_module.depth_profile
ros2 param describe /realsense rgb_camera.color_profile
ros2 param get /realsense decimation_filter.enable
```

Profil D455 tersebut didukung melalui USB 3 sesuai datasheet. Driver dapat
memilih profil default jika permintaan tidak didukung pada perangkat/firmware
terpasang: periksa log startup, bukan hanya nilai parameter. Sumber:
[datasheet D400, tabel 4-3](https://realsenseai.com/wp-content/uploads/2024/10/Intel-RealSense-D400-Series-Datasheet-October-2024.pdf),
[parameter RealSense ROS](https://github.com/realsenseai/realsense-ros/tree/ros2-master#parameters),
[pengaturan ZED](https://www.stereolabs.com/docs/integrations/ros-2/zed-stereo-node/).

Estimasi payload mentah pada 30 Hz, memakai format cloud wrapper yang diperiksa:
dua ZED (448x256, 16 byte/titik), satu RealSense XYZ (640x360, 16 byte/titik,
termasuk padding), dan RGB8 1280x720. Jumlahnya sekitar **303.6 MB/s atau
2.43 Gbit/s**, sebelum overhead DDS/Zenoh/TCP, CameraInfo dan TF. Ini bukan hasil
benchmark. Titik invalid dapat mengurangi payload RealSense, sedangkan format
driver atau resolusi berbeda dapat memperbesarnya. Jaringan 1 GbE tidak cukup
untuk payload maksimum semua stream sekaligus pada 30 Hz. Link 2.5 GbE pun
memiliki ruang sangat terbatas setelah overhead. Capture kamera 30 FPS tidak
berarti semua frame pasti tiba di Jetson pada 30 FPS. Wi-Fi dan beban GPU/CPU
juga dapat menurunkan FPS penerimaan.

30 FPS adalah target konfigurasi, belum merupakan hasil pengukuran hardware.
Kamera, PCL yang dihasilkan, dan PCL yang diterima jaringan dapat mempunyai
frekuensi berbeda. Tidak ada cap publikasi tambahan di konfigurasi Zenoh.

File profil dapat diganti saat launch:

```bash
ros2 launch toyota_bringup zedbox.launch.py \
  zed_config:=/home/user/config/zed_streaming.yaml \
  realsense_config:=/home/user/config/realsense_streaming.yaml
```

Untuk kepadatan PCL lebih tinggi, ubah YAML (misalnya ZED `FULL` atau matikan
decimation RealSense). Bandwidth dan waktu proses akan naik. Untuk jaringan
yang terbatas, kurangi kepadatan/frekuensi PCL atau resolusi RGB; kompresi RGB
memerlukan konfigurasi image transport dan consumer yang sesuai. Profil ini
tetap mengirim RGB raw agar consumer sebelumnya bisa memakai topic yang sama.

Jika ingin publikasi gambar/depth ZED pada 720p, pertahankan grab HD1080 lalu
atur `general.pub_resolution: CUSTOM` dan `general.pub_downscale_factor: 1.5`
di YAML ZED (hasil 1280x720). Ini tidak otomatis mengubah ukuran PCL COMPACT dan
tidak mengurangi bandwidth bridge saat hanya PCL ZED yang dikirim.

## Verifikasi pada perangkat

Setelah build ulang dan source workspace, jalankan launch sesuai perangkat.
Di ZED Box dan Jetson, ukur satu topic per waktu agar subscriber pengukuran tidak
menambah beban semua stream sekaligus:

```bash
ros2 topic hz /zed_01/zed_node/point_cloud/cloud_registered
ros2 topic hz /zed_02/zed_node/point_cloud/cloud_registered
ros2 topic hz /realsense/depth/color/points
ros2 topic hz /realsense/color/image_raw
ros2 topic bw /realsense/depth/color/points
ros2 run tf2_ros tf2_echo base_link realsense_depth_optical_frame
```

Cocokkan QoS subscriber pengukuran dengan publisher (lihat `ros2 topic info
<topic> --verbose` dan opsi CLI pada distro yang terpasang). Periksa log ZED
untuk ukuran grab/PCL dan FPS aktual; log RealSense untuk resolusi/FPS stream
yang benar-benar dibuka. Periksa juga `width`, `height`, `point_step` serta
`fields` dari PointCloud2 jika bandwidth berbeda dari estimasi. Perintah
`ros2 topic hz` mengukur laju penerimaan subscriber itu sendiri dan dapat ikut
terbatas oleh kemampuan host pengukuran.
