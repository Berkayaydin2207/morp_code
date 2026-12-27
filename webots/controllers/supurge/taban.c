#include "taban.h"
#include <math.h>

static double sinirla(double v) { return v > V_AZAMI ? V_AZAMI : (v < -V_AZAMI ? -V_AZAMI : v); }

/* Hata kilitlenir: acik bir "temizle" ve ardindan "kur" gelmeden robot yeniden hareket etmez. */
static void kilitle(Taban *t, int hata) {
  t->hata |= hata;
  t->durum = DURDU;
  t->vsol = t->vsag = 0;
  t->kurulu = false;
}

void taban_kur(Taban *t, bool kur, bool temizle, uint32_t simdi) {
  t->t_komut = simdi;
  if (temizle) {
    t->hata = 0;
    t->durum = KAPALI;
    t->kurulu = false;
    t->vsol = t->vsag = 0;
  }
  if (kur && t->durum == KAPALI) {
    t->kurulu = true;
    t->durum = HAZIR;
  }
}

void taban_komut(Taban *t, double vsol, double vsag, uint32_t simdi) {
  t->t_komut = simdi;
  if (t->durum == DURDU || t->durum == KAPALI)
    return;
  t->vsol = sinirla(vsol);
  t->vsag = sinirla(vsag);
  t->durum = (t->vsol != 0 || t->vsag != 0) ? SURUS : HAZIR;
}

static bool donmuyor(double istenen, double olculen) {
  return fabs(istenen) >= 0.05 && fabs(olculen) < 0.2 * fabs(istenen);
}

void taban_adim(Taban *t, TabanGiris g, uint32_t simdi, double *vsol, double *vsag) {
  const bool engel = g.tampon || g.ucurum, suruyor = t->durum == SURUS;
  const bool geri = suruyor && t->vsol <= 0 && t->vsag <= 0 && t->vsol + t->vsag < 0;
  /* Kacis kurali: engel hala algilaniyorsa yalniz yavas geri hareket serbesttir. */
  if (engel && geri) {
    if (!t->kacis) {
      t->kacis = true;
      t->t_kacis = simdi;
    }
  } else
    t->kacis = false;
  const bool gec = t->kacis && simdi - t->t_kacis >= KACIS_AZAMI;

  if (g.ucurum && ((suruyor && !geri) || gec))
    kilitle(t, H_UCURUM);
  if (t->kurulu && simdi - t->t_komut >= KOMUT_ZAMAN_ASIMI)
    kilitle(t, H_ZAMAN);
  if (g.tampon && ((suruyor && !geri) || gec))
    kilitle(t, H_TAMPON);
  if (t->durum == SURUS && (donmuyor(t->vsol, g.vsol) || donmuyor(t->vsag, g.vsag))) {
    if (!t->sikisiyor) {
      t->sikisiyor = true;
      t->t_sikisma = simdi;
    }
    if (simdi - t->t_sikisma >= SIKISMA) {
      kilitle(t, H_SIKISMA);
      t->sikisiyor = false;
    }
  } else
    t->sikisiyor = false;

  *vsol = *vsag = 0;
  if (t->durum != SURUS)
    return;
  *vsol = t->vsol;
  *vsag = t->vsag;
  if (t->kacis) {
    *vsol = fmax(*vsol, -V_KACIS);
    *vsag = fmax(*vsag, -V_KACIS);
  }
}
