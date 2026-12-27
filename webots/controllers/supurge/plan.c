#include "plan.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static unsigned char serbest[NY][NX];
#define TK 0.01                                       /* supurme izgarasi 1 cm */
#define TX 600
#define TY 500
static unsigned char temiz[TY][TX];

static bool icerde(int i, int j) { return i >= 0 && i < NX && j >= 0 && j < NY; }
static double uzaklik(Nokta a, Nokta b) { return hypot(a.x - b.x, a.y - b.y); }
static void ekle(Yol *y, double x, double yy) {
  if (y->sayi < NOKTA_AZAMI)
    y->n[y->sayi++] = (Nokta){x, yy};
}

/* Govde yaricapi + pay kadar uzakta olan, bilinen bos hucreler; yalniz robotun ulasabildigi parca kalir. */
void serbest_alan(double x, double y) {
  static unsigned char ham[NY][NX];
  static int kuyruk[NX * NY];
  const int k = (int)ceil((ROBOT_R + PAY) / HUCRE) + 1;
  for (int j = 0; j < NY; j++)
    for (int i = 0; i < NX; i++) {
      bool tamam = bos(i, j);
      for (int b = -k; b <= k && tamam; b++)
        for (int a = -k; a <= k; a++)
          if ((sqrt(a * a + b * b) - 0.5) * HUCRE < ROBOT_R + PAY &&
              (!icerde(i + a, j + b) || !bos(i + a, j + b))) { tamam = false; break; }
      ham[j][i] = tamam;
    }
  int i0, j0, bi = -1, bj = -1;
  hucre(x, y, &i0, &j0);
  double en = 1e9;
  for (int j = 0; j < NY; j++)
    for (int i = 0; i < NX; i++)
      if (ham[j][i] && hypot(i - i0, j - j0) < en) { en = hypot(i - i0, j - j0); bi = i; bj = j; }
  memset(serbest, 0, sizeof serbest);
  if (bi < 0)
    return;
  int bas = 0, son = 0;
  kuyruk[son++] = bj * NX + bi;
  serbest[bj][bi] = 1;
  while (bas < son) {
    const int c = kuyruk[bas++], i = c % NX, j = c / NX;
    static const int dx[4] = {1, -1, 0, 0}, dy[4] = {0, 0, 1, -1};
    for (int d = 0; d < 4; d++) {
      const int a = i + dx[d], b = j + dy[d];
      if (icerde(a, b) && ham[b][a] && !serbest[b][a]) { serbest[b][a] = 1; kuyruk[son++] = b * NX + a; }
    }
  }
}

static void yakin(Nokta p, int *i, int *j) {          /* en yakin serbest hucre */
  hucre(p.x, p.y, i, j);
  if (icerde(*i, *j) && serbest[*j][*i])
    return;
  const int i0 = *i, j0 = *j;
  double en = 1e9;
  for (int b = 0; b < NY; b++)
    for (int a = 0; a < NX; a++)
      if (serbest[b][a] && hypot(a - i0, b - j0) < en) { en = hypot(a - i0, b - j0); *i = a; *j = b; }
}

static bool gorus(int i0, int j0, int i1, int j1) {   /* iki hucre arasi duz gidilebilir mi */
  const int n = 2 * (abs(i1 - i0) > abs(j1 - j0) ? abs(i1 - i0) : abs(j1 - j0)) + 1;
  for (int k = 0; k <= n; k++)
    if (!serbest[(int)lround(j0 + (double)k * (j1 - j0) / n)][(int)lround(i0 + (double)k * (i1 - i0) / n)])
      return false;
  return true;
}

/* A*: f(n) = g(n) + h(n) (rapor, Denklem 2.16). Acik liste ikili yigindir. */
typedef struct { float f; int c; } Dugum;
static Dugum yigin[NX * NY * 8];
static int ns;
static void koy(float f, int c) {
  int k = ns++;
  while (k && yigin[(k - 1) / 2].f > f) { yigin[k] = yigin[(k - 1) / 2]; k = (k - 1) / 2; }
  yigin[k] = (Dugum){f, c};
}
static int al(void) {
  const int c = yigin[0].c;
  const Dugum s = yigin[--ns];
  int k = 0;
  for (;;) {
    int a = 2 * k + 1;
    if (a >= ns) break;
    if (a + 1 < ns && yigin[a + 1].f < yigin[a].f) a++;
    if (yigin[a].f >= s.f) break;
    yigin[k] = yigin[a];
    k = a;
  }
  yigin[k] = s;
  return c;
}

bool yol_bul(Nokta a, Nokta b, Yol *y) {
  static float g[NX * NY];
  static int onceki[NX * NY], iz[NX * NY];
  static unsigned char kapali[NX * NY];
  int i0, j0, i1, j1;
  yakin(a, &i0, &j0);
  yakin(b, &i1, &j1);
  if (!icerde(i0, j0) || !serbest[j0][i0] || !serbest[j1][i1])
    return false;
  if (!gorus(i0, j0, i1, j1)) {
    for (int k = 0; k < NX * NY; k++) { g[k] = 1e9f; kapali[k] = 0; }
    const int bas = j0 * NX + i0, hedef = j1 * NX + i1;
    ns = 0;
    g[bas] = 0;
    onceki[bas] = -1;
    koy((float)hypot(i1 - i0, j1 - j0), bas);
    while (ns) {
      const int c = al(), i = c % NX, j = c / NX;
      if (kapali[c]) continue;
      kapali[c] = 1;
      if (c == hedef) break;
      for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++) {
          const int p = i + dx, q = j + dy, k = q * NX + p;
          if ((!dx && !dy) || !icerde(p, q) || !serbest[q][p]) continue;
          if (dx && dy && (!serbest[j][p] || !serbest[q][i])) continue;
          const float yeni = g[c] + (dx && dy ? 1.41421f : 1.f);
          if (yeni < g[k] && ns < NX * NY * 8 - 1) {
            g[k] = yeni;
            onceki[k] = c;
            koy(yeni + (float)hypot(i1 - p, j1 - q), k);
          }
        }
    }
    if (!kapali[hedef])
      return false;
    int n = 0;
    for (int c = hedef; c >= 0; c = onceki[c]) iz[n++] = c;      /* hedeften basa dogru */
    int k = n - 1;
    while (k > 0) {                                              /* gorulebilen en uzak noktaya atla */
      int m = 0;
      while (m < k - 1 && !gorus(iz[k] % NX, iz[k] / NX, iz[m] % NX, iz[m] / NX)) m++;
      if (m > 0) {
        double x, yy;
        merkez(iz[m] % NX, iz[m] / NX, &x, &yy);
        ekle(y, x, yy);
      }
      k = m;
    }
  }
  ekle(y, b.x, b.y);
  return true;
}

void supurme_sifirla(void) { memset(temiz, 0, sizeof temiz); }

/* Agiz: dingilin 50-110 mm onunde, 180 mm genis. */
void supuruldu(Poz p) {
  const double c = cos(p.th), s = sin(p.th);
  for (double f = 0.05; f <= 0.1101; f += 0.005)
    for (double l = -AGIZ / 2; l <= AGIZ / 2 + 1e-6; l += 0.005) {
      const int i = (int)((p.x + c * f - s * l - X0) / TK), j = (int)((p.y + s * f + c * l - Y0) / TK);
      if (i >= 0 && i < TX && j >= 0 && j < TY) temiz[j][i] = 1;
    }
}

typedef struct { double a, b, y; bool bitti; } Serit;

/* Paralel seritler: bos satirlar bulunur, engelde bolunur, zaten temiz olan parcalar atlanir. */
void serit_planla(Nokta bas, Yol *y) {
  static Serit s[400];
  int n = 0, jmin = NY, jmax = -1;
  for (int j = 0; j < NY; j++)
    for (int i = 0; i < NX; i++)
      if (serbest[j][i]) { if (j < jmin) jmin = j; if (j > jmax) jmax = j; }
  if (jmax < 0)
    return;
  double x, y0, y1;
  merkez(0, jmin, &x, &y0);
  merkez(0, jmax, &x, &y1);
  const int adet = (int)ceil((y1 - y0) / SERIT - 1e-6);
  for (int k = 0; k <= adet; k++) {
    const double ys = k < adet ? y0 + k * SERIT : y1;            /* son serit duvara oturtulur */
    int i, j;
    hucre(0, ys, &i, &j);
    for (i = 0; i < NX; i++) {
      if (!serbest[j][i]) continue;
      int e = i;
      while (e + 1 < NX && serbest[j][e + 1]) e++;
      double xa, xb, t;
      merkez(i, j, &xa, &t);
      merkez(e, j, &xb, &t);
      i = e + 1;
      /* seritteki kirli kisimlari bul */
      double ilk = 0, sonk = -1;
      for (double q = xa; q <= xb + 0.05; q += TK) {
        bool kirli = false;
        if (q <= xb) {
          int say = 0, top = 0;
          for (double w = -AGIZ / 2; w < AGIZ / 2; w += TK) {
            const int p = (int)((q - X0) / TK), r = (int)((ys + w - Y0) / TK);
            if (p < 0 || p >= TX || r < 0 || r >= TY) continue;
            top++;
            say += !temiz[r][p];
          }
          kirli = top && say > 0.30 * top;
        }
        if (kirli) {
          if (sonk < 0) ilk = q;
          sonk = q;
        } else if (sonk >= 0 && (q - sonk > 0.20 || q > xb)) {
          if (sonk - ilk >= 0.04 && n < 400)
            s[n++] = (Serit){fmax(xa, ilk - 0.12), fmin(xb, sonk + 0.02), ys, false};
          sonk = -1;
        }
      }
    }
  }
  /* En yakin serit ucuna git (aradaki gecis A* ile) */
  static Yol gecici;
  Nokta p = bas;
  for (int tur = 0; tur < n; tur++) {
    int en = -1, uc = 0;
    double enk = 1e9;
    for (int k = 0; k < n; k++)
      if (!s[k].bitti)
        for (int e = 0; e < 2; e++) {
          const Nokta q = {e ? s[k].b : s[k].a, s[k].y};
          if (uzaklik(p, q) >= enk) continue;
          gecici.sayi = 0;
          if (!yol_bul(p, q, &gecici)) continue;
          double L = 0;
          Nokta o = p;
          for (int m = 0; m < gecici.sayi; m++) { L += uzaklik(o, gecici.n[m]); o = gecici.n[m]; }
          if (L < enk) { enk = L; en = k; uc = e; }
        }
    if (en < 0)
      break;
    s[en].bitti = true;
    yol_bul(p, (Nokta){uc ? s[en].b : s[en].a, s[en].y}, y);
    p = (Nokta){uc ? s[en].a : s[en].b, s[en].y};
    ekle(y, p.x, p.y);
  }
}

static void sadelestir(const Nokta *q, int a, int b, Yol *y) { /* Douglas-Peucker */
  double en = 0;
  int k = -1;
  const double L = uzaklik(q[a], q[b]);
  for (int i = a + 1; i < b; i++) {
    const double d = L < 1e-6 ? uzaklik(q[i], q[a])
                              : fabs((q[b].x - q[a].x) * (q[a].y - q[i].y) - (q[a].x - q[i].x) * (q[b].y - q[a].y)) / L;
    if (d > en) { en = d; k = i; }
  }
  if (en > 1.5 * HUCRE) { sadelestir(q, a, k, y); sadelestir(q, k, b, y); }
  else ekle(y, q[b].x, q[b].y);
}

/* Serbest alanin sinirini "sag el" kuraliyla izler: duvar veya engel hep robotun saginda kalir. */
void duvar_planla(Nokta bas, Yol *y) {
  static const int dx[8] = {1, 1, 0, -1, -1, -1, 0, 1}, dy[8] = {0, 1, 1, 1, 0, -1, -1, -1};
  static unsigned char gorulen[NY][NX];
  static Nokta q[NX * NY];
  static Yol tur;
  memset(gorulen, 0, sizeof gorulen);
  Nokta p = bas;
  for (int j = 1; j < NY - 1; j++)
    for (int i = 1; i < NX - 1; i++) {
      if (!serbest[j][i] || serbest[j - 1][i] || serbest[j - 1][i - 1] || gorulen[j][i]) continue;
      int a = i, b = j, d = 0, n = 0;
      do {
        merkez(a, b, &q[n].x, &q[n].y);
        n++;
        gorulen[b][a] = 1;
        int k;
        for (k = 0; k < 8; k++) {
          const int e = (d + 5 + k) % 8;
          if (serbest[b + dy[e]][a + dx[e]]) { d = e; break; }
        }
        if (k == 8) break;
        a += dx[d];
        b += dy[d];
      } while ((a != i || b != j) && n < NX * NY - 2);
      if (n < 12) continue;
      /* turu robota en yakin noktadan baslat */
      int en = 0;
      for (int k = 1; k < n; k++)
        if (uzaklik(q[k], p) < uzaklik(q[en], p)) en = k;
      static Nokta w[NX * NY + 1];
      for (int k = 0; k <= n; k++) w[k] = q[(en + k) % n];
      if (!yol_bul(p, w[0], y)) continue;
      tur.sayi = 0;
      sadelestir(w, 0, n / 2, &tur);
      sadelestir(w, n / 2, n, &tur);
      for (int k = 0; k < tur.sayi; k++) ekle(y, tur.n[k].x, tur.n[k].y);
      p = w[n];
    }
}
