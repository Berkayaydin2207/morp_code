#include "harita.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

float harita[NY][NX];
static float alan[NY][NX];

#define DOLU_ESIK 0.6f
#define BOS_ESIK -0.4f

bool dolu(int i, int j) { return harita[j][i] > DOLU_ESIK; }
bool bos(int i, int j) { return harita[j][i] < BOS_ESIK; }
void hucre(double x, double y, int *i, int *j) {
  *i = (int)floor((x - X0) / HUCRE);
  *j = (int)floor((y - Y0) / HUCRE);
}
void merkez(int i, int j, double *x, double *y) {
  *x = X0 + (i + 0.5) * HUCRE;
  *y = Y0 + (j + 0.5) * HUCRE;
}
double aci_sar(double a) { return atan2(sin(a), cos(a)); }

/* Webots taramayi soldan saga verir: ilk isin +180 derece, ortadaki isin tam on. */
double isin_acisi(int i, int n) { return M_PI - (i + 0.5) * 2 * M_PI / n; }

static bool icerde(int i, int j) { return i >= 0 && i < NX && j >= 0 && j < NY; }

static void guncelle(int i, int j, float d) {
  if (!icerde(i, j))
    return;
  harita[j][i] += d;
  if (harita[j][i] > 4) harita[j][i] = 4;
  if (harita[j][i] < -4) harita[j][i] = -4;
}

/* Isinin gectigi hucreler "bos", bittigi hucre "dolu" yonunde guncellenir (rapor, Denklem 2.13). */
void harita_ekle(Poz p, const float *r, int n, double enaz, double encok) {
  int i0, j0;
  hucre(p.x, p.y, &i0, &j0);
  for (int k = 0; k < n; k++) {
    if (!(r[k] > enaz) || !(r[k] < encok))
      continue;
    const double a = p.th + isin_acisi(k, n);
    int i1, j1;
    hucre(p.x + r[k] * cos(a), p.y + r[k] * sin(a), &i1, &j1);
    int dx = abs(i1 - i0), dy = -abs(j1 - j0), sx = i0 < i1 ? 1 : -1, sy = j0 < j1 ? 1 : -1, e = dx + dy, i = i0, j = j0;
    while (i != i1 || j != j1) {              /* Bresenham cizgisi */
      guncelle(i, j, -0.12f);
      const int e2 = 2 * e;
      if (e2 >= dy) { e += dy; i += sx; }
      if (e2 <= dx) { e += dx; j += sy; }
    }
    guncelle(i1, j1, 0.85f);
  }
}

/* Her dolu hucrenin cevresine can egrisi konur; tarama noktalari bu alana oturtulur. */
void harita_alan(void) {
  static float cekirdek[13][13];
  if (cekirdek[6][6] == 0)
    for (int b = -6; b <= 6; b++)
      for (int a = -6; a <= 6; a++)
        cekirdek[b + 6][a + 6] = (float)exp(-(a * a + b * b) * HUCRE * HUCRE / (2 * 0.04 * 0.04));
  memset(alan, 0, sizeof alan);
  for (int j = 6; j < NY - 6; j++)
    for (int i = 6; i < NX - 6; i++)
      if (dolu(i, j))
        for (int b = -6; b <= 6; b++)
          for (int a = -6; a <= 6; a++)
            if (cekirdek[b + 6][a + 6] > alan[j + b][i + a])
              alan[j + b][i + a] = cekirdek[b + 6][a + 6];
}

double alan_degeri(double x, double y) {
  const double u = (x - X0) / HUCRE - 0.5, v = (y - Y0) / HUCRE - 0.5;
  const int i = (int)floor(u), j = (int)floor(v);
  if (i < 0 || j < 0 || i >= NX - 1 || j >= NY - 1)
    return 0;
  const double a = u - i, b = v - j;
  return (1 - b) * ((1 - a) * alan[j][i] + a * alan[j][i + 1]) + b * ((1 - a) * alan[j + 1][i] + a * alan[j + 1][i + 1]);
}

static double puanla(Poz p, const double (*q)[2], int m) {
  const double c = cos(p.th), s = sin(p.th);
  double t = 0;
  for (int k = 0; k < m; k++)
    t += alan_degeri(p.x + c * q[k][0] - s * q[k][1], p.y + s * q[k][0] + c * q[k][1]);
  return m ? t / m : 0;
}

/* Odometri tahmininin cevresinde once kaba, sonra ince arama (rapor, Denklem 2.14). */
Poz tarama_oturt(Poz tahmin, const float *r, int n, double enaz, double encok, double *puan) {
  static double q[720][2];
  int m = 0;
  for (int k = 0; k < n && m < 720; k++)
    if (r[k] > enaz && r[k] < encok) {
      const double a = isin_acisi(k, n);
      q[m][0] = r[k] * cos(a);
      q[m++][1] = r[k] * sin(a);
    }
  Poz en = tahmin;
  double iyi = puanla(en, q, m) + 1e-3;
  for (int t = -4; t <= 4; t++)
    for (int b = -2; b <= 2; b++)
      for (int a = -2; a <= 2; a++) {
        Poz p = {tahmin.x + a * 0.02, tahmin.y + b * 0.02, tahmin.th + t * 0.01};
        const double s = puanla(p, q, m) - 0.02 * (abs(a) + abs(b)) * 0.1;
        if (s > iyi) { iyi = s; en = p; }
      }
  double adim = 0.01, adimt = 0.005;
  while (adim > 0.0008) {
    bool ilerledi = false;
    for (int e = 0; e < 6; e++) {
      Poz p = en;
      const double isaret = e % 2 ? 1 : -1;
      if (e < 2) p.x += isaret * adim;
      else if (e < 4) p.y += isaret * adim;
      else p.th += isaret * adimt;
      const double s = puanla(p, q, m);
      if (s > iyi) { iyi = s; en = p; ilerledi = true; }
    }
    if (!ilerledi) { adim /= 2; adimt /= 2; }
  }
  en.th = aci_sar(en.th);
  if (puan) *puan = iyi;
  return en;
}

bool harita_kaydet(const char *dosya) {
  FILE *f = fopen(dosya, "wb");
  if (!f)
    return false;
  fprintf(f, "P5\n%d %d\n255\n", NX, NY);
  for (int j = NY - 1; j >= 0; j--)
    for (int i = 0; i < NX; i++)
      fputc(dolu(i, j) ? 0 : bos(i, j) ? 255 : 160, f);
  fclose(f);
  return true;
}
