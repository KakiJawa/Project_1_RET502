# uts_lambo_sim_v6 — Simulasi UTS (Gazebo Harmonic + RViz2, ROS 2 Jazzy)

Arena 30 x 30 m bertema castle, bola/kotak berwarna, robot mobil Lamborghini.
**v6: robot mengikuti rute koordinat internal (bukan garis fisik di lantai), mengoreksi posisi dengan LiDAR, menampilkan deteksi warna/bentuk dari kamera, dan memotret tiap kotak.**

## Deteksi objek dari kamera (tambahan)
- Kamera memproses gambar berdasarkan warna HSV dan memberi kotak pembatas serta label seperti `biru - kotak`, `hijau - bulat`, atau `merah - persegi panjang`.
- Tampilan hasil tersedia di RViz pada panel **Kamera - deteksi objek (warna/bentuk)** dan topik ROS 2 `/camera/detections`.
- Foto inspeksi yang disimpan juga memakai gambar beranotasi jika pemrosesan kamera aktif.
- Deteksi ini berbasis segmentasi warna sederhana, bukan model AI. Hasilnya bergantung pada pencahayaan, warna material, ukuran objek, dan sudut kamera. Untuk robot nyata, kalibrasi rentang warna dan uji dengan objek sebenarnya sebelum dipakai untuk keselamatan; tetap gunakan LiDAR/ sensor jarak untuk menghindari tabrakan.
- Dependensi: `sudo apt install python3-opencv`.

## Perubahan dari v3
| Masalah di v3 | Perbaikan di v4 |
|---|---|
| Robot keluar jalur (DWA memotong tikungan, hanya 48 waypoint) | Pelacak rute koordinat Stanley (titik tiap 0.3 m) + profil kecepatan: melambat di tikungan, berhenti tepat di titik foto/finish |
| Odometri roda melenceng seiring waktu | Titik LiDAR dicocokkan (ICP) ke map yang diketahui tiap 0.1 detik, pose dikoreksi |
| Tidak ada foto | Berhenti di titik foto tiap kotak, menghadap kotak, memotret, putar kembali ke arah rute, lanjut |

## Urutan misi
START (kanan bawah) -> naik sisi kanan -> gerbang atas -> turun sisi kiri
-> **Kotak 1 (biru, kiri bawah)**: berhenti, menghadap kotak, foto
-> **Kotak 2 (hijau)**: berhenti, menghadap kotak, foto
-> sepanjang bawah -> **Kotak 3 (biru besar, kanan bawah)**: foto -> garis FINISH.

Titik foto dipilih otomatis dari map (`tools/generate.py`): jarak muka kotak 1.4-1.8 m dan ruang putar badan mobil cukup (>= 0.9 m dari obstacle).
Foto disimpan sebagai PNG di `~/uts_photos/`, foto terakhir juga tampil di RViz (panel "Foto kotak (terakhir)").

## Jalankan
```bash
pkill -f "gz sim"; pkill -f ruby; pkill -f rviz2       # bersihkan proses lama
cd ~/ros2_ws/src && unzip -o ~/Documents/uts_lambo_sim_v6.zip
ls ~/ros2_ws/src/uts_lambo_sim_v6/package.xml           # harus ada (kalau tidak: zip ter-extract bertingkat)
cd ~/ros2_ws && colcon build --packages-select uts_lambo_sim_v6
source install/setup.bash
ros2 launch uts_lambo_sim_v6 uts_sim.launch.py
```
Opsi: `v_max:=0.4` (lebih pelan), `use_loc:=0.0` (matikan koreksi LiDAR, pembanding), `photo_dir:=/home/ade/foto`,
`navigate:=false` (manual dengan teleop), `rviz:=false`, `gz_args:="-r -s"` (headless).

Log terminal tiap 2 detik: status (JALAN / MENGHADAP / dst.), kotak tujuan, sisa jarak, simpangan dari rute (cm), kecepatan,
status koreksi LiDAR. Saat foto: `[FOTO] ... tersimpan: <path>`.

## Uji offline (tanpa Gazebo/ROS)
```bash
python3 tools/sim_test.py                 # mobil virtual + LiDAR virtual + odometri melenceng
python3 tools/sim_test.py --noloc         # pembanding tanpa koreksi LiDAR
python3 tools/sim_test.py --drift 3 --png hasil.png
python3 tools/ros_stub_test.py            # node asli dengan ROS tiruan (alur foto + simpan PNG)
```
Hasil uji offline (simulator sendiri, bukan Gazebo): simpangan dari rute rata-rata ~0.7 cm, maks ~3 cm; ketiga foto
terambil dengan kamera menghadap pusat kotak (selisih < 1.5 derajat); tanpa koreksi LiDAR robot gagal (simpangan > 3 m).

## Mengatur perilaku
`DEFAULTS` di `scripts/nav_core.py` (edit lalu `colcon build` ulang): `v_max`, `a_lat` (kecepatan di tikungan), `k_cte`/`k_head`
(ketat/lembut mengikuti rute), `settle` (lama diam sebelum foto). Posisi kotak/titik foto: `tools/generate.py`
lalu `python3 tools/generate.py` (menghasilkan ulang world, URDF, layout, preview).

## Jika bermasalah
`bash ~/ros2_ws/src/uts_lambo_sim_v6/tools/diagnose.sh` di terminal kedua saat simulasi berjalan (mengecek topik, kamera, folder foto).
- Log `[FOTO] tidak ada gambar dari /camera/image_raw`: kamera tidak terbridge / sensor belum aktif; robot tetap lanjut tanpa foto.
- Robot mulai menyimpang dari rute dan log menulis `koreksi LiDAR tidak`: scan tidak cocok dengan map (map di world beda dengan layout.json).

## Isi
`worlds/uts_arena.sdf`, `urdf/lambo.urdf`, `config/` (bridge, rviz, layout + rute + titik foto), `scripts/` (navigator, nav_core,
photo_utils, arena_markers), `tools/` (generate, sim_test, simworld, ros_stub_test, diagnose), `docs/map_preview.png`.


## Perubahan v6
- Kamera mentah dan kamera deteksi digabung menjadi satu panel RViz: `Kamera + deteksi objek (warna/bentuk)` pada `/camera/detections`.
- Label deteksi diperbesar, kotak pembatas ditebalkan, dan latar gelap ditambahkan agar teks mudah dibaca.
- Garis lintasan dekoratif di arena Gazebo, garis lintasan di RViz, dan grid RViz dihilangkan.
- Navigasi tetap memakai rute koordinat internal dan koreksi/penghindaran rintangan berbasis LiDAR. Robot tidak membaca garis fisik di lantai; garis lintasan visual sudah dihapus. Deteksi kamera pada versi ini memberi label warna/bentuk, tetapi belum menjadi pengendali navigasi mandiri.

Build: `cd ~/ros2_ws && colcon build --packages-select uts_lambo_sim_v6 && source install/setup.bash`
Jalankan: `ros2 launch uts_lambo_sim_v6 uts_sim.launch.py`
