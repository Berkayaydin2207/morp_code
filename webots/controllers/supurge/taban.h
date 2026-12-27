/* TABAN KONTROLCUSU: ESP32'deki guvenlik mantiginin (fw/morp_base.cpp, surum 2) C dilindeki karsiligi.
 * Birimler: m/s ve ms. Oncelik sirasi: ucurum > haberlesme > tampon > sikisma. */
#ifndef TABAN_H
#define TABAN_H
#include <stdbool.h>
#include <stdint.h>

#define KOMUT_ZAMAN_ASIMI 200   /* ms: yeni komut gelmezse dur            */
#define V_AZAMI 0.40            /* m/s: teker hiz siniri                  */
#define V_KACIS 0.10            /* m/s: engel hala degerken geri cekilme  */
#define KACIS_AZAMI 1500        /* ms: en uzun geri cekilme               */
#define SIKISMA 800             /* ms: teker komut aliyor ama donmuyor    */

typedef enum { KAPALI, HAZIR, SURUS, DURDU } TabanDurum;
enum { H_ZAMAN = 1, H_TAMPON = 2, H_UCURUM = 4, H_SIKISMA = 64 };

typedef struct {
  TabanDurum durum;
  int hata;
  double vsol, vsag;            /* kabul edilen son komut */
  uint32_t t_komut, t_kacis, t_sikisma;
  bool kurulu, kacis, sikisiyor;
} Taban;

typedef struct { bool tampon, ucurum; double vsol, vsag; } TabanGiris; /* sensorler + olculen teker hizlari */

void taban_kur(Taban *t, bool kur, bool temizle, uint32_t simdi);       /* kur = "arm", temizle = "clear"      */
void taban_komut(Taban *t, double vsol, double vsag, uint32_t simdi);   /* hareket komutu                      */
void taban_adim(Taban *t, TabanGiris g, uint32_t simdi, double *vsol, double *vsag); /* 10 ms'de bir; motora giden hiz */
#endif
