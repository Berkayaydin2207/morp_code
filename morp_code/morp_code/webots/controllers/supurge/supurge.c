/* OTONOM MODULER ROBOT SUPURGE (MORP) - gorev programi
 *
 * Gorev sirasi:
 *   1. HARITA : robot bilinen bir turu atar, LiDAR ile odanin haritasini cikarir
 *   2. SERIT  : haritadan 16,2 cm aralikli seritler planlanir ve supurulur
 *   3. DUVAR  : duvar ve esya kenarlari, engel sagda kalacak sekilde donulur (yan firca sagda)
 *   4. TAMAM  : hala supurulmemis parca varsa yeniden gidilir
 *   5. DONUS  : baslangic noktasina donulur
 *
 * Bu program robotun gercek yerini BILMEZ. Yalniz teker enkoderi, LiDAR, tampon, ucurum ve ToF
 * sensorlerini okur. Gercek konumla olcum yapan program ayridir (controllers/hakem).
 *
 * controllerArgs "odometri" verilirse temizlikte LiDAR kullanilmaz (karsilastirma icin). */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <webots/distance_sensor.h>
#include <webots/led.h>
#include <webots/lidar.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/robot.h>
#include <webots/touch_sensor.h>
#include "harita.h"
#include "plan.h"
#include "taban.h"

#define DT 10                     /* ms: hiz kontrol periyodu (100 Hz) */
#define KOMUT_DT 50               /* ms: komut periyodu (20 Hz) */
#define TARAMA_DT 180             /* ms: LiDAR, 5,5 tur/s */
#define TEKER_R 0.035             /* m: yazilimin bildigi teker yaricapi */
#define IZ 0.230                  /* m: yazilimin bildigi iz genisligi */
#define HIZ 0.20                  /* m/s: temizlik hizi */
#define SURE_SINIRI 900.0         /* s: temizlik icin 15 dakika */
#define R_ENAZ 0.15
#define R_ENCOK 11.5

enum { HARITA, SERIT_G, DUVAR, TAMAM, DONUS, BITTI };
static const char *AD[] = {"HARITA", "SERIT", "DUVAR", "TAMAM", "DONUS", "BITTI"};

static const Nokta BASLANGIC = {0.6, 0.6};
static const Nokta TUR[] = {{3.9, 0.6}, {4.3, 1.0}, {4.3, 2.6}, {3.7, 3.4}, {2.4, 3.4}, {2.0, 2.7}, {0.6, 2.6},
                            {0.6, 1.6}, {2.0, 1.8}, {2.0, 0.6}, {0.6, 0.6}};

static WbDeviceTag motor[2], enkoder[2], tampon[2], ucurum[3], tof[3], lidar, firca, led;
static Taban taban;
static Poz poz = {0.6, 0.6, 0};   /* tahmini konum */
static Yol yol;
static int hedef, gorev = HARITA, tamir;
static Nokta onceki;
static bool donuyor = true, lidarli = true;
static int tampon_say, engel_say;
static double geri_kalan;         /* m: geri cekilme */

static uint32_t simdi(void) { return (uint32_t)(wb_robot_get_time() * 1000 + 0.5); }

static void yola_basla(void) {
  hedef = 0;
  onceki = (Nokta){poz.x, poz.y};
  donuyor = true;
}

static void planla(void) {        /* icinde bulunulan goreve gore yeni yol */
  yol.sayi = 0;
  serbest_alan(poz.x, poz.y);
  const Nokta p = {poz.x, poz.y};
  if (gorev == SERIT_G || gorev == TAMAM) serit_planla(p, &yol);
  else if (gorev == DUVAR) duvar_planla(p, &yol);
  else if (gorev == DONUS) yol_bul(p, BASLANGIC, &yol);
  yola_basla();
}

static void gorev_degistir(int yeni) {
  gorev = yeni;
  printf("[%6.1f s] gorev: %s\n", wb_robot_get_time(), AD[gorev]);
  if (gorev == SERIT_G) {
    if (harita_kaydet("../../sonuclar/harita.pgm")) printf("harita kaydedildi: sonuclar/harita.pgm\n");
    supurme_sifirla();
  }
  if (gorev != BITTI) {
    planla();
    printf("yeni yol: %d nokta\n", yol.sayi);
  }
  const bool temizlik = gorev == SERIT_G || gorev == DUVAR || gorev == TAMAM;
  wb_motor_set_velocity(firca, temizlik ? 12 : 0);
}

/* Yol bitince siradaki goreve gec. */
static void siradaki(void) {
  switch (gorev) {
    case HARITA: gorev_degistir(SERIT_G); break;
    case SERIT_G: gorev_degistir(DUVAR); break;
    case DUVAR: gorev_degistir(TAMAM); break;
    case TAMAM:
      if (++tamir < 3 && yol.sayi > 0) gorev_degistir(TAMAM);
      else gorev_degistir(DONUS);
      break;
    default: gorev_degistir(BITTI);
  }
}

/* Haritada olmayan bir sey var mi? Onde ise true; bulunan noktalar haritaya engel olarak eklenir. */
static bool yeni_engel(const float *r, int n, double kalan) {
  int on = 0;
  const double ileri = ROBOT_R + fmin(0.15, kalan + 0.03);
  for (int tur = 0; tur < 2; tur++) {
    for (int k = 0; k < n; k++) {
      if (!(r[k] > R_ENAZ) || r[k] > 1.5) continue;
      const double a = isin_acisi(k, n), x = r[k] * cos(a), y = r[k] * sin(a);
      const double gx = poz.x + r[k] * cos(a + poz.th), gy = poz.y + r[k] * sin(a + poz.th);
      if (alan_degeri(gx, gy) > 0.05) continue;            /* haritadaki bir duvar */
      if (tur == 0) on += x > 0 && x < ileri && fabs(y) < ROBOT_R + 0.02;
      else {
        int i, j;
        hucre(gx, gy, &i, &j);
        if (i >= 0 && i < NX && j >= 0 && j < NY) harita[j][i] = 4;
      }
    }
    if (on < 3) return false;
  }
  harita_alan();
  return true;
}

/* Serit takibi (rapor, Denklem 2.8): once hedefe don, sonra cizgide kal. */
static void surus(double *v, double *w, bool yakin_engel) {
  *v = *w = 0;
  while (hedef < yol.sayi) {
    const Nokta b = yol.n[hedef];
    const double L = hypot(b.x - onceki.x, b.y - onceki.y);
    const double aci = L > 0.02 ? atan2(b.y - onceki.y, b.x - onceki.x) : atan2(b.y - poz.y, b.x - poz.x);
    const double kalan = (b.x - poz.x) * cos(aci) + (b.y - poz.y) * sin(aci);
    if (L < 0.01 || kalan < 0.012) {                       /* noktaya varildi */
      onceki = b;
      hedef++;
      donuyor = true;
      continue;
    }
    const double e = -(poz.x - b.x) * sin(aci) + (poz.y - b.y) * cos(aci);
    const double hata = aci_sar(aci - atan(4 * e) - poz.th);
    if (donuyor && fabs(hata) < 0.06) donuyor = false;
    if (fabs(hata) > 0.6) donuyor = true;
    if (donuyor) {
      *w = fmax(0.25, fmin(1.4, 3 * fabs(hata))) * (hata > 0 ? 1 : -1);
      return;
    }
    *v = fmin(HIZ, 0.04 + sqrt(2 * 0.4 * kalan));
    if (yakin_engel) *v = fmin(*v, 0.10);
    *w = fmax(-1.2, fmin(1.2, 3 * hata));
    return;
  }
}

int main(int argc, char **argv) {
  wb_robot_init();
  for (int i = 1; i < argc; i++)
    if (!strcmp(argv[i], "odometri")) lidarli = false;

  const char *yan[2] = {"sol", "sag"};
  char ad[32];
  for (int i = 0; i < 2; i++) {
    sprintf(ad, "%s motor", yan[i]);
    motor[i] = wb_robot_get_device(ad);
    wb_motor_set_position(motor[i], INFINITY);
    wb_motor_set_velocity(motor[i], 0);
    sprintf(ad, "%s enkoder", yan[i]);
    enkoder[i] = wb_robot_get_device(ad);
    wb_position_sensor_enable(enkoder[i], DT);
    sprintf(ad, "%s tampon", yan[i]);
    tampon[i] = wb_robot_get_device(ad);
    wb_touch_sensor_enable(tampon[i], DT);
  }
  for (int i = 0; i < 3; i++) {
    sprintf(ad, "ucurum %d", i);
    ucurum[i] = wb_robot_get_device(ad);
    wb_distance_sensor_enable(ucurum[i], DT);
    sprintf(ad, "tof %d", i);
    tof[i] = wb_robot_get_device(ad);
    wb_distance_sensor_enable(tof[i], KOMUT_DT);
  }
  lidar = wb_robot_get_device("RPLIDAR A1M8");
  wb_lidar_enable(lidar, TARAMA_DT);
  firca = wb_robot_get_device("firca motoru");
  wb_motor_set_position(firca, INFINITY);
  wb_motor_set_velocity(firca, 0);
  led = wb_robot_get_device("durum isigi");

  double enk[2] = {0, 0}, hizo[2] = {0, 0}, hedefv[2] = {0, 0}, rampa[2] = {0, 0}, t_basla = 0, yer_x = 0, yer_y = 0, yer_t = 0;
  bool ilk = true;
  Poz son = poz;
  int tarama = 0;
  uint32_t t_tarama = 0;

  for (int i = 0; i < (int)(sizeof TUR / sizeof TUR[0]); i++) yol.n[yol.sayi++] = TUR[i];
  yola_basla();
  printf("[   0.0 s] gorev: HARITA (temizlikte %s)\n", lidarli ? "LiDAR ile konum" : "yalniz odometri");

  while (wb_robot_step(DT) != -1) {
    const uint32_t t = simdi();

    /* --- 1. Odometri (rapor, Denklem 2.10-2.11) --- */
    double d[2];
    for (int i = 0; i < 2; i++) {
      const double e = wb_position_sensor_get_value(enkoder[i]);
      d[i] = ilk || isnan(e) ? 0 : (e - enk[i]) * TEKER_R;
      if (!isnan(e)) enk[i] = e;
      hizo[i] += 0.2 * (d[i] / (DT / 1000.0) - hizo[i]);
    }
    if (ilk) { ilk = false; taban_kur(&taban, true, true, t); continue; }
    const double ds = (d[0] + d[1]) / 2, dth = (d[1] - d[0]) / IZ;
    poz.x += ds * cos(poz.th + dth / 2);
    poz.y += ds * sin(poz.th + dth / 2);
    poz.th = aci_sar(poz.th + dth);

    /* --- 2. LiDAR: harita cikarma veya konum duzeltme --- */
    const bool temizlik = gorev >= SERIT_G && gorev <= TAMAM;
    if (t - t_tarama >= TARAMA_DT && wb_lidar_get_range_image(lidar)) {
      t_tarama = t;
      const float *r = wb_lidar_get_range_image(lidar);
      const int n = wb_lidar_get_horizontal_resolution(lidar);
      if (gorev == HARITA) {
        if (tarama > 2) poz = tarama_oturt(poz, r, n, R_ENAZ, R_ENCOK, NULL);
        if (tarama < 5 || hypot(poz.x - son.x, poz.y - son.y) > 0.05 || fabs(aci_sar(poz.th - son.th)) > 0.08) {
          harita_ekle(poz, r, n, R_ENAZ, R_ENCOK);
          harita_alan();
          son = poz;
          tarama++;
        }
      } else if (lidarli && gorev != BITTI) {
        double puan;
        const Poz p = tarama_oturt(poz, r, n, R_ENAZ, R_ENCOK, &puan);
        if (puan > 0.35) poz = p;                          /* kotu eslesmede odometriyle devam */
        if (geri_kalan <= 0 && !donuyor && hedef < yol.sayi &&
            yeni_engel(r, n, hypot(yol.n[hedef].x - poz.x, yol.n[hedef].y - poz.y))) {
          engel_say++;
          printf("[%6.1f s] haritada olmayan engel: harita guncellendi, yeniden planlaniyor\n", t / 1000.0);
          planla();
        }
      }
    }
    if (temizlik) supuruldu(poz);

    /* --- 3. Sensorler --- */
    TabanGiris g = {false, false, hizo[0], hizo[1]};
    g.tampon = wb_touch_sensor_get_value(tampon[0]) > 0 || wb_touch_sensor_get_value(tampon[1]) > 0;
    bool yakin_engel = false;
    for (int i = 0; i < 3; i++) {
      if (wb_distance_sensor_get_value(ucurum[i]) > 0.045) g.ucurum = true;
      if (wb_distance_sensor_get_value(tof[i]) < 0.10) yakin_engel = true;
    }

    /* --- 4. Gorev ve hareket komutu (20 Hz) --- */
    if (t % KOMUT_DT == 0) {
      double v = 0, w = 0;
      if (gorev == SERIT_G && t_basla == 0) t_basla = t / 1000.0;
      if (taban.durum == DURDU) {                          /* guvenlik durdurdu: temizle, kur, geri cekil */
        printf("[%6.1f s] taban durdu (hata %d), geri cekiliyor\n", t / 1000.0, taban.hata);
        tampon_say += (taban.hata & (H_TAMPON | H_SIKISMA)) != 0;
        taban_kur(&taban, true, true, t);
        geri_kalan = 0.10;
        yer_x = poz.x; yer_y = poz.y;
      } else if (gorev == BITTI) {
        /* dur */
      } else if (t_basla > 0 && t / 1000.0 - t_basla > SURE_SINIRI) {
        printf("[%6.1f s] sure doldu\n", t / 1000.0);
        gorev_degistir(BITTI);
      } else if (geri_kalan > 0) {
        v = -0.10;
        geri_kalan -= 0.10 * KOMUT_DT / 1000.0;
        if (geri_kalan <= 0) {
          if (lidarli && gorev != HARITA) {                /* carpilan yeri haritaya isle */
            int i, j;
            for (int k = -2; k <= 2; k++) {
              hucre(yer_x + 0.19 * cos(poz.th + 0.2 * k), yer_y + 0.19 * sin(poz.th + 0.2 * k), &i, &j);
              if (i > 0 && i < NX && j > 0 && j < NY) harita[j][i] = 4;
            }
            harita_alan();
            planla();
          } else if (hedef < yol.sayi) {                   /* LiDAR yok: bu noktayi atla */
            hedef++;
            onceki = (Nokta){poz.x, poz.y};
            donuyor = true;
          }
        }
      } else {
        surus(&v, &w, yakin_engel);
        if (hedef >= yol.sayi) siradaki();
      }
      /* uzun sure ayni yerde kalindiysa noktayi atla */
      if (hypot(poz.x - yer_x, poz.y - yer_y) > 0.05 || gorev == BITTI) { yer_x = poz.x; yer_y = poz.y; yer_t = t / 1000.0; }
      else if (t / 1000.0 - yer_t > 15 && hedef < yol.sayi) { hedef++; onceki = (Nokta){poz.x, poz.y}; yer_t = t / 1000.0; }
      taban_komut(&taban, v - w * IZ / 2, v + w * IZ / 2, t);
    }

    /* --- 5. Taban: guvenlik + 1 m/s2 rampa --- */
    taban_adim(&taban, g, t, &hedefv[0], &hedefv[1]);
    for (int i = 0; i < 2; i++) {
      const double adim = 1.0 * DT / 1000.0;
      if (taban.durum == DURDU) rampa[i] = 0;
      else rampa[i] += fmax(-adim, fmin(adim, hedefv[i] - rampa[i]));
      wb_motor_set_velocity(motor[i], rampa[i] / TEKER_R);
    }
    wb_led_set(led, taban.durum == DURDU ? 1 : gorev == BITTI ? 3 : 2);

    char veri[160];                                        /* hakem yalniz bu ozeti okur */
    sprintf(veri, "%s %.4f %.4f %.4f %d %d", AD[gorev], poz.x, poz.y, poz.th, tampon_say, engel_say);
    wb_robot_set_custom_data(veri);
  }
  wb_robot_cleanup();
  return 0;
}
