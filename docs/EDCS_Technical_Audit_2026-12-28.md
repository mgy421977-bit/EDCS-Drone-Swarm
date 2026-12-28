# EDCS — Teknik Denetim ve Demo Hazırlık Raporu
**Tarih:** 2026-12-28  
**İncelenen taban:** `main` @ `de1d26e413b36bc4e7666d83156a3803ab040956`  
**Çalışma branch'i:** `edcs/audit-demo-2026-12-28`  
**Kapsam:** Mevcut 2D simülasyonun denetimi; yeni mimari/özellik geliştirmesi yok.

## 1. Yönetici özeti

EDCS mevcut haliyle deterministik kuvvet kurallarıyla çalışan bir 2D sürü simülasyonu prototipidir. Kodda formasyon hedeflerine çekim, komşu etkileşimleri, skor tabanlı katsayı ayarı ve CSV/görsel çıktısı bulunur. Ancak README'deki bazı ifadeler mevcut uygulamanın kanıtladığından daha güçlüdür. Bu sürüm gerçek GPS ölçümü, gerçek RSSI/radyo bağlantısı, IMU füzyonu veya fiziksel uçuş doğrulaması yapmaz.

**Demo durumu:** Kaynak kod ve çalıştırma komutları incelendi; bu denetim oturumunda tam uygulama yerel ortamda çalıştırılamadı. Çalışma konteynerinin GitHub'a doğrudan ağ erişimi DNS aşamasında başarısız oldu. Bu nedenle çalışma sonucu/başarı metriği üretilmiş gibi raporlanmıyor.

## 2. Bulgular

| Öncelik | Bulgu | Etki |
|---|---|---|
| Kritik | Referans seçimi GPS fix okumuyor; en küçük ID'li aktif drone'u referans seçiyor. | "One-shot GPS" iddiası kod tarafından doğrulanmıyor. |
| Kritik | Referans zinciri ilerlemediğinde fallback, bağlantı mesafesini kontrol etmeden kalan dronelara slot atıyor. | Dağıtık komşu zinciri/erişilebilirlik kanıtı geçersizleşiyor. |
| Yüksek | `formation_ready=True`, bütün aktif dronelara slot ulaştığı doğrulanmadan atanıyor. | Kısmi başlatma başarılıymış gibi raporlanabilir. |
| Yüksek | `self_healing()` en yakın aktif drone'a doğru basit çekim kuvveti uyguluyor. | Kayıp slotu tespit etme, yeniden tahsis ve bağlantı onarımı uygulanmıyor. |
| Yüksek | Çarpışma metriği her adımda yakın çiftleri sayıyor; özet bu değerleri topluyor. | "Toplam olay" aslında çift-zaman/adım gözlem sayısı; benzersiz çarpışma olayı değil. |
| Yüksek | Kayıp sonrası formasyon hatası yalnızca aktif dronelardan hesaplanıyor. | Dronenin kaybı hata metriğini yapay biçimde düşürebilir; kurtarma erken ilan edilebilir. |
| Orta | `random` CLI seçeneği, slot üretiminde grid dalına düşüyor. | Kullanıcı random seçtiğini sanırken grid alıyor. |
| Orta | Hız `np.clip` ile eksen bazında sınırlandırılıyor. | 2D hız vektörünün normu V_MAX'i aşabilir (en çok yaklaşık √2·V_MAX). |
| Orta | Drones/steps/plot_every/loss ID/loss_step için girdi doğrulaması yok. | Geçersiz girdiler hatalı sonuç veya çalışma zamanı hatası üretebilir. |

## 3. Kanıt sınırları

- `requirements.txt`: yalnızca `numpy` ve `matplotlib`.
- README, IMU+RSSI füzyonunu konsept/dokümantasyon olarak tanımlıyor; simülatör kodunda IMU, RSSI, EKF veya gerçek radyo katmanı yok.
- Komşuluklar fiziksel mesafeyle hesaplanıyor; paket kaybı, gecikme, bant genişliği veya bağlantı kesilmesi modellenmiyor.
- Simülasyon 2D ve basitleştirilmiş kuvvet modeli kullanıyor; aerodinamik, batarya, rüzgâr, sensör gürültüsü, aktüatör sınırları ve gerçek uçuş kontrol döngüsü yok.
- Bu nedenle sonuçlar yalnızca yazılım prototipi içi davranış göstergesidir; uçuş güvenliği veya saha başarısı kanıtı değildir.

## 4. Demo öncesi kabul testleri

1. **Tekrarlanabilirlik:** Sabit random seed ile aynı girdiler aynı CSV metriklerini üretmeli.
2. **Formasyon başlatma:** Bağlantı grafiği kopuksa başlatma başarısız/kısmi olarak raporlanmalı; fallback ile görünmez slot dağıtımı yapılmamalı.
3. **Slot bütünlüğü:** Her aktif drone için benzersiz ve geçerli slot ataması doğrulanmalı.
4. **Kayıp testi:** Geçerli drone kaybında aktif sayısı tam bir azalmalı; geçersiz ID reddedilmeli.
5. **Kurtarma metriği:** Kayıp sonrası ölçüm, kayıp öncesi aktif drone/slot kapsamıyla karşılaştırılmalı; eşik belirli sayıda ardışık adım korunmadan recovery denmemeli.
6. **Çarpışma metriği:** Yakın çift sayısı, benzersiz çiftler ve adım bazlı gözlemler ayrı isimlerle raporlanmalı.
7. **Hız sınırı:** Hız vektör normu `<= V_MAX` olmalı.
8. **CLI doğrulama:** Pozitif drone/step sayısı, pozitif plot aralığı, geçerli kayıp ID ve adım aralığı zorunlu olmalı.
9. **Çalıştırma çıktısı:** Grid ve circle için PNG + CSV + özet rapor üretimi doğrulanmalı.

## 5. Önerilen çalışma sırası

- Aşama A — mevcut kodu değişiklik yapmadan çalıştırma ve temel çıktıları alma.
- Aşama B — deterministik seed ve test edilebilir giriş noktası ekleme.
- Aşama C — yukarıdaki metrik/başlatma/CLI kusurlarını yalnızca mevcut mimari içinde düzeltme.
- Aşama D — grid/circle + drone-loss senaryolarını yeniden çalıştırma ve CSV sonuçlarını raporlama.
- Aşama E — daha sonra, ayrı bir doğrulama aşaması olarak SITL/HIL değerlendirmesi.

## 6. Güvenlik ve kapsam notu

Bu rapor yalnızca araştırma simülasyonunun yazılım kalitesini ve iddia-doğrulama tutarlılığını değerlendirir. Fiziksel drone sürüsü için operasyonel kullanım, güvenli uçuş veya savunma yeterliliği iddiası içermez. `main` branch'ine hiçbir değişiklik yapılmamıştır.


## 7. Correction pass and verification (2026-12-28)

Changes committed only on `edcs/audit-demo-2026-12-28`; `main` remains unchanged.

- Removed the fallback that assigned slots without a valid geometric neighbor path. `formation_ready` is true only when all active drones received a slot.
- Clarified that the temporary reference is simulated and no GPS sensor/input is read.
- Restricted the self-healing heuristic to currently reachable geometric neighbors.
- Limited the velocity vector norm to `V_MAX`, not each component independently.
- Removed the unsupported `random` formation CLI choice.
- Added CLI validation for positive counts/plot interval and valid loss drone/step.
- Added optional `--seed` for deterministic initial scatter.
- Added a ten-consecutive-step recovery threshold, evaluated only over survivors with valid assigned slots. Recovery is unavailable when survivor slot coverage is incomplete.

Automated tests cover disconnected propagation, vector speed limit, persistent recovery, missing survivor slots, invalid loss IDs and CLI validation. These tests are software-level checks only and do not validate radio/RSSI, GPS, IMU, aircraft dynamics, flight safety or field operation.
