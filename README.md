# Moto Jízda

Webová aplikace (PWA) pro záznam jízdy na motorce: GPS trasa, rychlost, zrychlení a brzdění v g, náklon, automatická pauza, historie jízd, statistiky, grafy a přehrávání jízdy na mapě.

Otevři v Safari na iPhonu, klepni na Sdílet → Přidat na plochu.

Náklon se počítá z gyroskopu a rychlosti (sin φ = v·ω/g), protože akcelerometr na motorce náklon nevidí. Data zůstávají jen v telefonu (IndexedDB).
