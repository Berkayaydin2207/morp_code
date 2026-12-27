/* HARITA: LiDAR taramasindan doluluk izgarasi cikarir ve taramayi haritaya oturtarak konumu duzeltir. */
#ifndef HARITA_H
#define HARITA_H
#include <stdbool.h>

#define HUCRE 0.025     /* m: bir hucrenin kenari */
#define NX 240          /* 6 m */
#define NY 200          /* 5 m */
#define X0 (-0.5)
#define Y0 (-0.5)

typedef struct { double x, y, th; } Poz;

extern float harita[NY][NX];              /* log-olasilik: > 0 dolu, < 0 bos, 0 bilinmiyor */

bool dolu(int i, int j);
bool bos(int i, int j);
void hucre(double x, double y, int *i, int *j);
void merkez(int i, int j, double *x, double *y);
double aci_sar(double a);

void harita_ekle(Poz p, const float *r, int n, double enaz, double encok);  /* taramayi haritaya isler */
void harita_alan(void);                                                     /* oturtma icin yumusak alan */
Poz tarama_oturt(Poz tahmin, const float *r, int n, double enaz, double encok, double *puan);
double alan_degeri(double x, double y);                                     /* 1: duvarin ustunde, 0: uzak */
bool harita_kaydet(const char *dosya);                                      /* PGM resmi */
double isin_acisi(int i, int n);
#endif
