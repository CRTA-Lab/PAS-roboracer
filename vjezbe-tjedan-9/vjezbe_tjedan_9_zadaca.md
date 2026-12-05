# Zadaća – Vježbe, tjedan 9
## Lokalizacija: particle filter i lokalna odometrija

**Cilj:** Usporediti lokalizaciju particle filtra i lokalnu odometriju (rf2o) sa stvarnom pozicijom vozila (ground truth) te objasniti rezultate.

Upute za pokretanje simulatora nalaze se u `/vjezbe-primjeri/README.md`. Simulator objavljuje stvarnu poziciju vozila na temi `/ego_racecar/odom` (i kao TF `map -> ego_racecar/base_link`). To je ground truth s kojim uspoređujete rezultate.

---

## 1. Particle filter i ground truth

1. Pokrenite simulator (mapa `levine`) i particle filter: `ros2 launch particle_filter localize_launch.py sim:=true`. Postavite početnu poziciju alatom **2D Pose Estimate** u RVizu.
2. Napišite ROS 2 čvor (ili snimite `ros2 bag` pa obradite u Pythonu) koji uspoređuje `/pf/pose/odom` s `/ego_racecar/odom` i računa pogrešku položaja (m) i orijentacije (°) kroz vrijeme. Pazite: particle filter procjenjuje položaj **lidara**, koji je 0.275 m ispred `base_link`, uzmite to u obzir kod usporedbe.
3. Odvozite jedan krug. **Priložite graf pogreške kroz vrijeme i graf obiju putanja na istoj slici.** Kolika je srednja i maksimalna pogreška? Na kojim je dijelovima staze pogreška najveća?
4. Ponovite mjerenje **bez zadavanja početne pozicije**, uz globalnu inicijalizaciju. Konvergira li filtar i koliko mu za to treba?

---

## 2. Lokalna odometrija i ground truth

1. Pokrenite rf2o: `ros2 launch rf2o_laser_odometry rf2o_laser_odometry.launch.py config:=/sim_ws/src/rf2o_laser_odometry/config/rf2o_sim.yaml`.
2. Usporedite `/odom_rf2o` s `/ego_racecar/odom`. rf2o kreće iz (0, 0, 0), pa prije usporedbe obje putanje svedite na isti početak. **Priložite graf usporedbe.**
3. Odvozite isti krug. Usporedite prijeđeni put i ukupni zakret. Što rf2o procjenjuje dobro, a što loše? Gdje pogreška najbrže raste?
4. Pokrenite particle filter tako da kao odometriju koristi rf2o i ponovite mjerenje iz zadatka 1.3. Usporedite i kratko komentirajte rezultate.
   ```bash
   ros2 run particle_filter particle_filter --ros-args --params-file \
     /sim_ws/src/particle_filter/config/localize_sim.yaml -p odometry_topic:=/odom_rf2o
   ```

---

## 3. Analiza

1. Usporedite dio staze s najvećom i dio s najmanjom pogreškom. Što lidar „vidi” na jednom, a što na drugom mjestu?
2. Promijenite barem dva parametra u `localize_sim.yaml` (npr. `max_particles`, `motion_dispersion_x`, `angle_step`, `z_hit`/`sigma_hit`). Prije mjerenja zapišite što očekujete, a zatim pokažite stvarni utjecaj na pogrešku na dijelu staze gdje je bila najveća.
3. Ponovite mjerenje iz zadatka 1.3 na još dvije mape: levine_blocked, levine_obs. U 1 tablicu napišite što očekujete prije usporedbe, te zatim usporedite pogreške s onima na mapi `levine`. (mapa se zadaje pri pokretanju simulatora, a particle filter nakon toga treba ponovno pokrenuti)

---

## 4. Prijedlog poboljšanja

Predložite poboljšanje koje bi smanjilo pogrešku lokalizacije na dijelovima staze gdje je bila najveća. Obrazložite zašto bi prijedlog pomogao i koje su mu mane. 

---

**Predaja:** kratki izvještaj (PDF, maksimalno 2 stranice) s 2 grafičke usporedbe - 1.3 i 2.2, te odgovorima.
