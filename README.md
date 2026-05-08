# A* Otonom Araç Rotalama ve Path Planning Simülasyonu

Bu proje, otonom araçların engellerle dolu bir grid (ızgara) haritasında başlangıç noktasından hedefe ulaşabilmesi için **A* (A-Star) Pathfinding** algoritmasını kullanarak optimum rotayı hesaplar ve modern bir arayüzle bunu görselleştirir.

## Özellikler

- **A* Algoritması Desteği:** En kısa ve optimum rotayı sezgisel (heuristic) olarak bulur.
- **Karanlık Modern Arayüz (GUI):** `customtkinter` kullanılarak şık ve modern bir tasarım sunulur.
- **Gerçek Zamanlı Çizim:** Kullanıcı harita üzerine serbestçe tıklayıp sürükleyerek engeller çizebilir veya silebilir.
- **Animasyonlu Araç:** Hedefe ulaşan optimum rota bulunduktan sonra sarı bir araç animasyonu haritada hareket eder.
- **Dinamik Seçim:** Başlangıç ve Hedef noktaları haritada istenilen yere taşınabilir.
- **Simülasyon Hızı Ayarı:** Algoritmanın çalışma hızını gösteren kaydırıcı ile algoritmanın haritayı nasıl taradığını adım adım izleyebilirsiniz.
- **İstatistik Paneli:** Gidilen mesafe (G Score), taranan düğüm sayısı ve açık listedeki durum gibi veriler canlı takip edilebilir.

## Kurulum ve Çalıştırma

Öncelikle projenin çalışması için gereken Python modüllerini yükleyin:

```bash
pip install -r requirements.txt
```

Ardından uygulamayı başlatmak için ana dosyayı çalıştırın:

```bash
python main.py
```

## Kullanım Kılavuzu

1. Mod Seçici üzerinden **Engel Ekle**'yi seçin ve fare ile sol basılı tutarak duvarlar çekin.
2. **Başlangıç Seç** veya **Hedef Seç** ile noktaların yerini belirleyin.
3. Kapatmak istediğiniz yollar olursa **Engel Sil** modunu kullanarak silebilirsiniz.
4. **Algoritmayı Çalıştır** butonuna basın ve A* algoritmasının çalışmasını görsel olarak izleyin.
5. Aynı engellerle uygulamayı tekrar denemek isterseniz **Rotayı Sıfırla** butonuna tıklamanız yeterlidir.
