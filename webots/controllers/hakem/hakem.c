/* HAKEM: robotun GERCEK yerini bilir, robota hicbir bilgi vermez. Yalniz olcer:
 *   - supurulen alan / ulasilabilir alan (rapor, Denklem 2.18), 1 cm izgara
 *   - konum hatasi, tampon sayisi, sure
 * Zemini boyar, ekrana ozet yazar ve sonuclari "sonuclar" klasorune kaydeder.
 *
 * controllerArgs: 1) sonuc dosyasinin adi
 *                 "engel"     : 60. saniyede haritada olmayan kutuyu koyar
 *                 "koltuksuz" : odada tekli koltuk yok (rapordaki oda) */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <webots/display.h>
#include <webots/robot.h>
#include <webots/supervisor.h>

#define DT 50
#define GX 500
#define GY 400
#define AGIZ 1
#define FIRCA 2
enum { KANEPE, SEHPA, DOLAP, KOLTUK, KUTU, ESYA_SAYISI };
/* esyalarin kapladigi yer: x0, y0, x1, y1 (m) */
static const double ESYA[ESYA_SAYISI][4] = {{0, 3.15, 1.9, 4}, {2.6, 1.4, 3.6, 2.1}, {4.45, 0, 5, .55}, {4.2, 3.2, 5, 4}, {1.35, 1.15, 1.65, 1.45}};
static bool var_mi[ESYA_SAYISI] = {true, true, true, true, false};   /* kutu sonradan gelir */

static unsigned char engel[GY][GX], ulasilir[GY][GX], temiz[GY][GX];
static int ulasilir_say;

/* Ulasilabilir zemin: 16,5 cm yaricapli govde carpmadan durabildigi yerlerden, agzin yetistigi alan. */
static void alan_hesapla(void) {
  static unsigned char merkez[GY][GX];
  static int kuyruk[GX * GY];
  memset(engel, 0, sizeof engel);
  memset(merkez, 0, sizeof merkez);
  memset(ulasilir, 0, sizeof ulasilir);
  for (int j = 0; j < GY; j++)
    for (int i = 0; i < GX; i++) {
      const double x = (i + .5) * .01, y = (j + .5) * .01;
      bool uygun = x >= .165 && x <= 5 - .165 && y >= .165 && y <= 4 - .165;
      for (int k = 0; k < ESYA_SAYISI; k++) {
        if (!var_mi[k]) continue;
        const double *e = ESYA[k], dx = fmax(fmax(e[0] - x, 0), x - e[2]), dy = fmax(fmax(e[1] - y, 0), y - e[3]);
        if (dx == 0 && dy == 0) engel[j][i] = 1;
        if (hypot(dx, dy) < .165) uygun = false;
      }
      merkez[j][i] = uygun;
    }
  int bas = 0, son = 0;                       /* baslangictan gidilebilen parca */
  kuyruk[son++] = 60 * GX + 60;
  merkez[60][60] = 2;
  while (bas < son) {
    const int c = kuyruk[bas++], i = c % GX, j = c / GX;
    for (int d = 0; d < 4; d++) {
      const int a = i + (d == 0) - (d == 1), b = j + (d == 2) - (d == 3);
      if (a >= 0 && a < GX && b >= 0 && b < GY && merkez[b][a] == 1) { merkez[b][a] = 2; kuyruk[son++] = b * GX + a; }
    }
  }
  const int k = 14;                           /* hypot(11, 9) = 14,2 cm */
  ulasilir_say = 0;
  for (int j = 0; j < GY; j++)
    for (int i = 0; i < GX; i++) {
      bool var = false;
      for (int b = -k; b <= k && !var; b++)
        for (int a = -k; a <= k; a++)
          if (a * a + b * b <= 202 && i + a >= 0 && i + a < GX && j + b >= 0 && j + b < GY && merkez[j + b][i + a] == 2) { var = true; break; }
      ulasilir[j][i] = var && !engel[j][i];
      ulasilir_say += ulasilir[j][i];
    }
}

static WbDeviceTag ekran;
static void boya(int i, int j, int yeni) {
  if (i < 0 || i >= GX || j < 0 || j >= GY || engel[j][i] || (temiz[j][i] & yeni)) return;
  const bool ilk = !temiz[j][i];
  temiz[j][i] |= yeni;
  if (yeni == FIRCA && !ilk) return;
  wb_display_set_color(ekran, yeni == AGIZ ? 0x38B27A : 0xF2C14E);
  wb_display_set_opacity(ekran, ilk ? 0.55 : 0.75);
  wb_display_fill_rectangle(ekran, 2 * i, 2 * (GY - 1 - j), 2, 2);
}

int main(int argc, char **argv) {
  wb_robot_init();
  const char *ad = argc > 1 ? argv[1] : "supurge";
  bool engelli = false;
  for (int i = 2; i < argc; i++) {
    if (!strcmp(argv[i], "engel")) engelli = true;
    if (!strcmp(argv[i], "koltuksuz")) var_mi[KOLTUK] = false;
  }
  WbNodeRef robot = wb_supervisor_node_get_from_def("SUPURGE"), kutu = wb_supervisor_node_get_from_def("YENI_KUTU");
  WbFieldRef veri = wb_supervisor_node_get_field(robot, "customData");
  ekran = wb_robot_get_device("zemin");
  WbImageRef parke = wb_display_image_load(ekran, "parke.png");
  if (parke) wb_display_image_paste(ekran, parke, 0, 0, false);
  alan_hesapla();
  printf("ulasilabilir zemin: %.2f m2\n", ulasilir_say * 1e-4);

  char dosya[128];
  sprintf(dosya, "../../sonuclar/kapsama_%s.csv", ad);
  FILE *csv = fopen(dosya, "w");
  if (csv) fprintf(csv, "sure_s,kapsama_agiz_yuzde,kapsama_fircali_yuzde,konum_hatasi_cm,x,y,tahmin_x,tahmin_y\n");
  double t0 = -1, son_yaz = -1, hata_top = 0, hata_enb = 0, agizy = 0, topy = 0, gecen = 0, yol = 0, ox = 0, oy = 0, t90 = -1;
  int hata_say = 0, tampon = 0, engel_say = 0;
  bool kondu = false;

  while (wb_robot_step(DT) != -1) {
    const double t = wb_robot_get_time(), *p = wb_supervisor_node_get_position(robot), *R = wb_supervisor_node_get_orientation(robot);
    const double x = p[0], y = p[1], c = R[0], s = R[3];
    char durum[32] = "";
    double ex = 0, ey = 0, eth = 0;
    const char *v = wb_supervisor_field_get_sf_string(veri);
    if (!v || sscanf(v, "%31s %lf %lf %lf %d %d", durum, &ex, &ey, &eth, &tampon, &engel_say) < 6) continue;
    const bool temizlik = !strcmp(durum, "SERIT") || !strcmp(durum, "DUVAR") || !strcmp(durum, "TAMAM");
    const bool bitti = !strcmp(durum, "BITTI");
    if (temizlik && t0 < 0) { t0 = t; ox = x; oy = y; }
    if (t0 >= 0 && !bitti) gecen = t - t0;

    if (engelli && kutu && !kondu && t0 >= 0 && gecen > 60 && hypot(x - 1.5, y - 1.3) > .6) {
      const double yer[3] = {1.5, 1.3, .15};
      wb_supervisor_field_set_sf_vec3f(wb_supervisor_node_get_field(kutu, "translation"), yer);
      kondu = true;
      var_mi[KUTU] = true;
      alan_hesapla();
      printf("[%6.1f s] haritada olmayan kutu odaya kondu\n", t);
    }
    if (temizlik) {
      for (double f = .05; f <= .1101; f += .005)                       /* agiz 180 x 60 mm */
        for (double l = -.09; l <= .0901; l += .005)
          boya((int)((x + c * f - s * l) * 100), (int)((y + s * f + c * l) * 100), AGIZ);
      for (double f = -.05; f <= .0501; f += .005)                      /* yan firca, cap 100 mm */
        for (double l = -.05; l <= .0501; l += .005)
          if (f * f + l * l <= .0025)
            boya((int)((x + c * (.1 + f) - s * (-.115 + l)) * 100), (int)((y + s * (.1 + f) + c * (-.115 + l)) * 100), FIRCA);
    }
    const double hata = hypot(ex - x, ey - y) * 100;
    if (t0 >= 0 && !bitti) {
      hata_top += hata; hata_say++;
      if (hata > hata_enb) hata_enb = hata;
      yol += hypot(x - ox, y - oy); ox = x; oy = y;
    }
    if (t - son_yaz >= 1 || bitti) {
      son_yaz = t;
      int a = 0, b = 0;
      for (int j = 0; j < GY; j++)
        for (int i = 0; i < GX; i++)
          if (ulasilir[j][i]) { a += temiz[j][i] & AGIZ; b += temiz[j][i] != 0; }
      agizy = 100. * a / ulasilir_say;
      topy = 100. * b / ulasilir_say;
      if (t90 < 0 && topy >= 90) t90 = gecen;
      if (csv && t0 >= 0) { fprintf(csv, "%.1f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f\n", gecen, agizy, topy, hata, x, y, ex, ey); fflush(csv); }
      char yazi[256];
      sprintf(yazi, "%s   sure %02d:%02d   kapsama %%%.1f (yalniz agiz %%%.1f)   konum hatasi %.1f cm   tampon %d",
              durum, (int)gecen / 60, (int)gecen % 60, topy, agizy, hata, tampon);
      wb_supervisor_set_label(0, yazi, .01, .01, .08, 0x10243A, 0, "Arial");
    }
    if (bitti) {
      if (csv) fclose(csv);
      sprintf(dosya, "../../sonuclar/sonuc_%s.txt", ad);
      FILE *f = fopen(dosya, "w");
      FILE *cikti[2] = {f, stdout};
      for (int k = 0; k < 2; k++)
        if (cikti[k])
          fprintf(cikti[k], "Senaryo: %s\nUlasilabilir zemin: %.2f m2\nTemizlik suresi: %.1f dakika\nKapsama, agiz + yan firca: %%%.1f\n"
                  "Kapsama, yalniz agiz: %%%.1f\n%%90 kapsamaya ulasma: %.1f dakika (-1: ulasilmadi)\nGidilen yol: %.0f m\n"
                  "Konum hatasi: ortalama %.1f cm, en buyuk %.1f cm\nTampon temasi: %d\nHaritada olmayan engel algilama: %d\n",
                  ad, ulasilir_say * 1e-4, gecen / 60, topy, agizy, t90 < 0 ? -1 : t90 / 60, yol, hata_say ? hata_top / hata_say : 0, hata_enb, tampon, engel_say);
      if (f) fclose(f);
      sprintf(dosya, "../../sonuclar/zemin_%s.png", ad);
      WbImageRef r = wb_display_image_copy(ekran, 0, 0, 2 * GX, 2 * GY);
      wb_display_image_save(ekran, r, dosya);
      wb_robot_step(DT);
      if (getenv("MORP_CIK")) wb_supervisor_simulation_quit(0);
      else wb_supervisor_simulation_set_mode(WB_SUPERVISOR_SIMULATION_MODE_PAUSE);
      wb_robot_step(DT);
      break;
    }
  }
  while (wb_robot_step(DT) != -1) {}
  wb_robot_cleanup();
  return 0;
}
