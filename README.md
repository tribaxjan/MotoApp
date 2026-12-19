# Moto Jízda

Webová aplikace (PWA) pro záznam jízdy na motorce: GPS trasa, rychlost, zrychlení a brzdění v g, náklon, automatická pauza, historie jízd, statistiky, grafy a přehrávání jízdy na mapě.

Otevři v Safari na iPhonu, klepni na Sdílet → Přidat na plochu.

Náklon se počítá z gyroskopu a rychlosti (sin φ = v·ω/g), protože akcelerometr na motorce náklon nevidí. Data zůstávají jen v telefonu (IndexedDB).

## Testeři a nové verze

Pozvánka pro kamarády (iPhone i Android): `pozvanka.html`, tedy https://tribaxjan.github.io/MotoApp/pozvanka.html

Při každém vydání:
1. Zvyš `VERSION` v `app.js`, `?v=` v `index.html` a `sw.js`, verzi cache v `sw.js` a číslo v `version.json`.
2. Přidej řádek do `CHANGES` v `app.js` (testerům se ukáže v okně Co je nového).
3. Push na `main`. Otevřené aplikace při návratu do popředí nabídnou Aktualizovat.

## Android aplikace (APK)

Složka `android-app/` je obal z Capacitoru, který načítá web https://tribaxjan.github.io/MotoApp/. Obsah se proto aktualizuje sám, nový APK je potřeba jen při změně v `android-app/` (oprávnění, ikona, nativní pluginy).

GitHub Actions (`.github/workflows/android.yml`) APK sestaví při každé změně v `android-app/` na `main` a nahraje ho na stálý odkaz:
https://github.com/tribaxjan/MotoApp/releases/download/android/moto-jizda.apk

APK je podepsaný testovacím klíčem `android-app/test.keystore` (heslo je ve workflow). Klíč je veřejný, slouží jen pro testování. Pro Google Play se vytvoří nový, tajný klíč.
