/* PLANLAYICI: kayitli haritadan serit, duvar turu ve engelsiz gecis yolu uretir. */
#ifndef PLAN_H
#define PLAN_H
#include "harita.h"

#define ROBOT_R 0.165      /* m: govde yaricapi */
#define PAY 0.045          /* m: govde ile engel arasindaki pay */
#define AGIZ 0.18          /* m: emis agzi genisligi */
#define SERIT 0.162        /* m: serit araligi = 0.18 x 0.9 (rapor, Denklem 2.17) */
#define NOKTA_AZAMI 4000

typedef struct { double x, y; } Nokta;
typedef struct { Nokta n[NOKTA_AZAMI]; int sayi; } Yol;

void serbest_alan(double x, double y);                 /* robot merkezinin gidebilecegi hucreler */
bool yol_bul(Nokta a, Nokta b, Yol *y);                /* A* ile engelsiz gecis; noktalari y'ye ekler */
void serit_planla(Nokta bas, Yol *y);                  /* henuz supurulmemis yerlerin seritleri */
void duvar_planla(Nokta bas, Yol *y);                  /* duvar ve engel cevresi: engel hep sagda (yan firca) */
void supuruldu(Poz p);                                 /* tahmini konuma gore supurulen alani isaretle */
void supurme_sifirla(void);
#endif
