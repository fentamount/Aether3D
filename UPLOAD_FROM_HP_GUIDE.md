# Panduan build Aether3D dari HP Android

Panduan ini mengasumsikan Anda hanya memakai HP. Kompilasi Android dilakukan oleh GitHub Actions; HP hanya dipakai untuk mengunggah source, memulai workflow, dan mengunduh APK.

## Persiapan

1. Unduh `Aether3D-Stage04D-AndroidCI-source.zip` ke folder Download HP.
2. Buat repository GitHub kosong, misalnya `Aether3D-Android`.
3. Pastikan repository memakai branch utama `main` dan workflow Actions diizinkan berjalan pada repository tersebut.

## Cara A — GitHub Codespaces melalui browser HP

1. Buka repository GitHub di Chrome, aktifkan **Desktop site**, lalu buka tab **Code**.
2. Buat Codespace pada branch `main` (menu **Codespaces → Create codespace**). Tunggu sampai terminal Codespaces tersedia.
3. Upload ZIP Stage 04D ke repository melalui **Add file → Upload files** di halaman repository, lalu commit file ZIP tersebut. Kembali ke Codespace dan jalankan:

   ```bash
   git pull
   unzip -q Aether3D-Stage04D-AndroidCI-source.zip -d /tmp/aether3d-stage04d
   cp -a /tmp/aether3d-stage04d/Aether3D/. .
   rm Aether3D-Stage04D-AndroidCI-source.zip
   git add -A
   git commit -m "Add Aether3D Stage 04D Android CI source"
   git push
   ```

4. Bila Git meminta identitas commit, set satu kali dengan `git config --global user.name "Nama Anda"` dan `git config --global user.email "email GitHub Anda"`, lalu ulangi commit.
5. Periksa repository: folder `.github/workflows/` harus berisi `android-ndk-verify.yml`.

## Cara B — Termux di HP

1. Instal Termux dari sumber resmi Termux, buka aplikasi, lalu jalankan:

   ```bash
   pkg update
   pkg install git unzip
   termux-setup-storage
   ```

2. Clone repository kosong Anda dan salin ZIP dari folder Download:

   ```bash
   git clone https://github.com/USERNAME/REPOSITORY.git
   cd REPOSITORY
   cp /sdcard/Download/Aether3D-Stage04D-AndroidCI-source.zip .
   unzip -q Aether3D-Stage04D-AndroidCI-source.zip -d /tmp/aether3d-stage04d
   cp -a /tmp/aether3d-stage04d/Aether3D/. .
   rm Aether3D-Stage04D-AndroidCI-source.zip
   git add -A
   git commit -m "Add Aether3D Stage 04D Android CI source"
   git push
   ```

3. Ganti `USERNAME/REPOSITORY` dengan alamat repository Anda. Jika Git meminta identitas commit, atur `user.name` dan `user.email` seperti pada Cara A.

## Menjalankan build dari GitHub

1. Buka repository GitHub → tab **Actions**.
2. Pilih workflow **Android NDK + Vulkan + SPIR-V verification**.
3. Tekan **Run workflow**, pilih branch `main`, lalu tekan tombol konfirmasi **Run workflow**.
4. Buka run terbaru. Job `Host upstream dependencies + 228 native tests` memeriksa dependensi upstream dan tes C++. Job `arm64-v8a NDK + SPIR-V + Debug APK` mengompilasi shader, cross-compile NDK, lalu menjalankan Gradle.
5. APK hanya tersedia bila job Android berhasil. Pada bagian **Artifacts**, unduh `aether3d-debug-apk`. Ekstrak ZIP artifact tersebut untuk memperoleh `app-debug.apk`.
6. Di HP, buka `app-debug.apk`. Bila diminta, izinkan aplikasi browser/pengelola berkas memasang aplikasi dari sumber tersebut, lalu lanjutkan instalasi.

## Bila workflow gagal

1. Buka run yang merah dan lihat langkah pertama yang gagal. Jangan hanya melihat status akhir job.
2. Unduh artifact **`aether3d-android-diagnostics`** (bila tersedia). Isinya dapat mencakup `shader-compile.log`, `android-cmake-configure.log`, `android-cmake-build.log`, dan `gradle-assemble-debug.log`.
3. Untuk kegagalan host, unduh **`aether3d-host-upstream-logs`**, khususnya `host-upstream-configure.log`, `host-upstream-build.log`, atau `host-upstream-ctest.log`.
4. Buka log, salin bagian error pertama beserta sekitar 20–40 baris konteks, lalu kirimkan untuk dianalisis. Jika artifact log belum tersedia, buka langkah yang gagal di GitHub Actions dan salin teks merah dari bagian log.

## Catatan penting

- Workflow tidak memerlukan `gradlew` di repository; Gradle 8.7 disediakan oleh GitHub Actions.
- Target native APK dibatasi ke `arm64-v8a`, Android minimum API 26, compile/target API 34.
- Job host upstream memerlukan akses jaringan untuk mengambil GLM, Vulkan Memory Allocator, dan GoogleTest. Job Android juga mengambil VMA serta dependensi Gradle.
- Keberhasilan build APK tidak otomatis membuktikan kompatibilitas runtime dengan semua GPU. Uji instalasi dan Vulkan pada perangkat fisik tetap diperlukan.
