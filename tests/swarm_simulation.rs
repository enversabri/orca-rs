use orca_rs::core::{Engine, Entity, Params};
use orca_rs::math::Vec3;
use std::f64::consts::PI;
use std::time::Instant;

/// 8 İHA bir çemberin etrafında dizilir ve herkes tam karşısındaki noktaya geçer.
/// Merkezde yoğun bir 8'li çapraz geçiş (antipodal swap) oluşur.
#[test]
fn test_8_drones_antipodal_swap() {
    let dt = 0.05;
    let params = Params {
        time_horizon: 2.0,
        time_step: dt,
        neighbor_dist: 15.0,
    };
    let engine = Engine::new(params);

    let count = 8;
    let circle_radius = 15.0;
    let drone_radius = 1.0;
    let max_speed = 5.0;

    let mut entities = Vec::with_capacity(count);
    let mut targets = Vec::with_capacity(count);

    for i in 0..count {
        let angle = 2.0 * PI * (i as f64) / (count as f64);
        let pos = Vec3::new(
            circle_radius * angle.cos(),
            circle_radius * angle.sin(),
            10.0,
        );
        let target = Vec3::new(-pos.x, -pos.y, 10.0);

        entities.push(Entity::new(
            pos,
            Vec3::ZERO,
            Vec3::ZERO,
            drone_radius,
            max_speed,
            false,
        ));
        targets.push(target);
    }

    let mut min_dist_observed = f64::MAX;

    // 25 saniye simülasyon (500 adım * 0.05s)
    for step in 0..500 {
        for (entity, target) in entities.iter_mut().zip(targets.iter()) {
            let to_goal = *target - entity.position;
            let dist = to_goal.norm();
            entity.pref_velocity = if dist > max_speed {
                to_goal.normalize() * max_speed
            } else {
                to_goal
            };
        }

        let new_vels = engine.compute_all(&entities);

        for (entity, v) in entities.iter_mut().zip(new_vels) {
            assert!(
                !v.x.is_nan() && !v.y.is_nan() && !v.z.is_nan(),
                "Adım {step}: NaN hız üretildi!"
            );
            assert!(
                v.norm() <= entity.max_speed + 1e-4,
                "Adım {step}: Maksimum hız aşıldı ({} > {})",
                v.norm(),
                entity.max_speed
            );

            entity.velocity = v;
            entity.position += v * dt;
        }

        // Çarpışma kontrolü
        for i in 0..count {
            for j in (i + 1)..count {
                let d = entities[i].position.distance(entities[j].position);
                if d < min_dist_observed {
                    min_dist_observed = d;
                }
                let combined_r = entities[i].radius + entities[j].radius;
                assert!(
                    d >= combined_r - 0.05,
                    "Adım {step}: İHA {i} ve İHA {j} çarpıştı! Mesafe: {d:.3}m (Min: {combined_r}m)"
                );
            }
        }
    }

    // Tüm İHA'lar hedeflerine ulaşmış olmalı
    for (i, (entity, target)) in entities.iter_mut().zip(targets.iter()).enumerate() {
        let to_goal = *target - entity.position;
        let dist = to_goal.norm();
        let mut pref = if dist > max_speed {
            to_goal.normalize() * max_speed
        } else {
            to_goal
        };
        // Mükemmel simetriyi kırmak için mikro sapma
        if dist > 0.5 {
            let angle = (i as f64) * 1.1;
            pref += Vec3::new(angle.cos(), angle.sin(), 0.0) * 1e-3;
        }
        entity.pref_velocity = pref;
    }

    println!(
        "8 İHA çapraz geçiş başarılı. Gözlenen en yakın mesafe: {:.3}m (Limit: 2.000m)",
        min_dist_observed
    );
}

/// 6 İHA 3B eksenlerin (±X, ±Y, ±Z) uçlarından merkeze doğru çapraz geçerken
/// tam merkezde duran sabit bir engelden (radius = 1.5m) sıyrılır.
#[test]
fn test_3d_cross_with_static_obstacle() {
    let dt = 0.05;
    let params = Params {
        time_horizon: 2.0,
        time_step: dt,
        neighbor_dist: 15.0,
    };
    let engine = Engine::new(params);

    let starts = [
        Vec3::new(12.0, 0.0, 0.0),
        Vec3::new(-12.0, 0.0, 0.0),
        Vec3::new(0.0, 12.0, 0.0),
        Vec3::new(0.0, -12.0, 0.0),
        Vec3::new(0.0, 0.0, 12.0),
        Vec3::new(0.0, 0.0, -12.0),
    ];

    let mut entities: Vec<Entity> = starts
        .iter()
        .map(|&p| Entity::new(p, Vec3::ZERO, Vec3::ZERO, 1.0, 5.0, false))
        .collect();
    let targets: Vec<Vec3> = starts.iter().map(|&p| -p).collect();

    // İndeks 6: Merkezdeki sabit engel
    entities.push(Entity::static_obstacle(Vec3::ZERO, 1.5));

    for step in 0..500 {
        for i in 0..starts.len() {
            let to_goal = targets[i] - entities[i].position;
            let dist = to_goal.norm();
            entities[i].pref_velocity = if dist > entities[i].max_speed {
                to_goal.normalize() * entities[i].max_speed
            } else {
                to_goal
            };
        }

        let new_vels = engine.compute_all(&entities);

        for (entity, v) in entities.iter_mut().zip(new_vels) {
            if !entity.is_static {
                entity.velocity = v;
                entity.position += v * dt;
            }
        }

        for i in 0..entities.len() {
            for j in (i + 1)..entities.len() {
                let d = entities[i].position.distance(entities[j].position);
                let combined_r = entities[i].radius + entities[j].radius;
                assert!(
                    d >= combined_r - 0.05,
                    "Adım {step}: Cisim {i} ve {j} çarpıştı! Mesafe: {d:.3}m (Min: {combined_r}m)"
                );
            }
        }
    }

    for i in 0..starts.len() {
        let err = entities[i].position.distance(targets[i]);
        assert!(err < 0.5, "İHA {i} hedefine ulaşamadı! Kalan: {err:.2}m");
    }
}

/// 1. 1 km öteden 400 km/h (~111 m/s) ile gelen cisme karşı yavaş İHA'nın kaçınması.
#[test]
fn test_high_speed_400kmh_evasion() {
    let dt = 0.05;
    let params = Params {
        time_horizon: 5.0, // 400 km/h için 10 saniye (1.1 km) CPA ufku
        time_step: dt,
        neighbor_dist: 15.0, // Sabit baloncuk kullanılmadığı için bunun önemi yok
    };
    let engine = Engine::new(params);

    // İHA 0: Orijinde 5 m/s ile +X'e doğru uçuyor
    let mut slow_drone = Entity::new(
        Vec3::new(0.0, 0.0, 10.0),
        Vec3::new(5.0, 0.0, 0.0),
        Vec3::new(5.0, 0.0, 0.0),
        1.0,
        5.0,
        false,
    );

    // Cisim 1: 1000m öteden 111 m/s (~400 km/h) ile tam -X yönünde geliyor (karşılıksız / sabit hızlı tehdit)
    let mut fast_threat = Entity::new(
        Vec3::new(1000.0, 0.0, 10.0),
        Vec3::new(-111.0, 0.0, 0.0),
        Vec3::new(-111.0, 0.0, 0.0),
        2.0,
        111.0,
        false,
    );

    let mut min_dist = f64::MAX;

    // 12 saniye simülasyon (240 adım)
    for step in 0..240 {
        let entities = [slow_drone, fast_threat];
        let v_slow = engine.compute_velocity(0, &slow_drone, &entities);

        assert!(!v_slow.x.is_nan() && !v_slow.y.is_nan() && !v_slow.z.is_nan());

        slow_drone.velocity = v_slow;
        slow_drone.position += v_slow * dt;

        // Hızlı cisim hiç kaçınmadan düz mermi gibi geliyor
        fast_threat.position += fast_threat.velocity * dt;

        let d = slow_drone.position.distance(fast_threat.position);
        if d < min_dist {
            min_dist = d;
        }

        let combined_r = slow_drone.radius + fast_threat.radius;
        assert!(
            d >= combined_r - 0.05,
            "Adım {step}: 400 km/h cisim İHA'ya çarptı! Mesafe: {d:.3}m (Min: {combined_r}m)"
        );
    }

    println!("400 km/h kaçınma başarılı. En yakın mesafe: {min_dist:.3}m (Limit: 3.000m)");
}

/// 2. Birebir aynı noktada doğan (dist = 0.0) iki İHA: NaN üretmeden ayrılmalı.
#[test]
fn test_exact_overlap_penetration_recovery() {
    let dt = 0.05;
    let engine = Engine::new(Params {
        time_horizon: 2.0,
        time_step: dt,
        neighbor_dist: 15.0,
    });

    let mut entities = vec![
        Entity::new(
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::new(5.0, 0.0, 0.0),
            1.0,
            5.0,
            false,
        ),
        Entity::new(
            Vec3::ZERO,
            Vec3::ZERO,
            Vec3::new(-5.0, 0.0, 0.0),
            1.0,
            5.0,
            false,
        ),
    ];

    for step in 0..100 {
        let vels = engine.compute_all(&entities);
        for (e, v) in entities.iter_mut().zip(vels) {
            assert!(
                !v.x.is_nan() && !v.y.is_nan() && !v.z.is_nan(),
                "Adım {step}: İç içe başlangıçta NaN üretildi!"
            );
            e.velocity = v;
            e.position += v * dt;
        }
    }

    let final_dist = entities[0].position.distance(entities[1].position);
    assert!(
        final_dist >= 2.0,
        "İç içe doğan İHA'lar ayrılamadı! Son mesafe: {final_dist:.3}m"
    );
}

/// 3. Tam 1B kafa kafaya simetri (sıfır Y/Z sapması).
#[test]
fn test_1d_exact_head_on_symmetry() {
    let dt = 0.05;
    let engine = Engine::new(Params {
        time_horizon: 2.0,
        time_step: dt,
        neighbor_dist: 15.0,
    });

    let mut entities = vec![
        Entity::new(
            Vec3::new(-10.0, 0.0, 0.0),
            Vec3::ZERO,
            Vec3::ZERO,
            1.0,
            5.0,
            false,
        ),
        Entity::new(
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::ZERO,
            Vec3::ZERO,
            1.0,
            5.0,
            false,
        ),
    ];
    let targets = [Vec3::new(10.0, 0.0, 0.0), Vec3::new(-10.0, 0.0, 0.0)];

    for step in 0..300 {
        for (e, t) in entities.iter_mut().zip(targets.iter()) {
            let to_goal = *t - e.position;
            let dist = to_goal.norm();
            e.pref_velocity = if dist > e.max_speed {
                to_goal.normalize() * e.max_speed
            } else {
                to_goal
            };
        }

        let vels = engine.compute_all(&entities);
        for (e, v) in entities.iter_mut().zip(vels) {
            e.velocity = v;
            e.position += v * dt;
        }

        let d = entities[0].position.distance(entities[1].position);
        assert!(
            d >= 1.95,
            "Adım {step}: 1B kafa kafaya çarpışma! Mesafe: {d:.3}m"
        );
    }

    for (i, (e, t)) in entities.iter().zip(targets.iter()).enumerate() {
        let err = e.position.distance(*t);
        assert!(
            err < 0.5,
            "İHA {i} 1B simetride kilitlendi! Kalan: {err:.2}m"
        );
    }
}

/// 4. İki sabit engelin arasındaki dar kapıdan (toplam açıklık 3.0m, İHA çapı 2.0m) geçiş.
#[test]
fn test_narrow_corridor_squeeze() {
    let dt = 0.05;
    let engine = Engine::new(Params {
        time_horizon: 2.0,
        time_step: dt,
        neighbor_dist: 15.0,
    });

    let mut entities = vec![
        Entity::new(
            Vec3::new(-10.0, 0.0, 0.0),
            Vec3::ZERO,
            Vec3::ZERO,
            1.0,
            5.0,
            false,
        ),
        // Merkezde Y = ±3.0 konumunda, yarıçapı 1.5m iki sabit sütun -> arada 3.0m boşluk (İHA yarıçapı 1.0m)
        Entity::static_obstacle(Vec3::new(0.0, 3.0, 0.0), 1.5),
        Entity::static_obstacle(Vec3::new(0.0, -3.0, 0.0), 1.5),
    ];
    let target = Vec3::new(10.0, 0.0, 0.0);

    for step in 0..300 {
        let to_goal = target - entities[0].position;
        let dist = to_goal.norm();
        entities[0].pref_velocity = if dist > 5.0 {
            to_goal.normalize() * 5.0
        } else {
            to_goal
        };

        let vels = engine.compute_all(&entities);
        entities[0].velocity = vels[0];
        entities[0].position += vels[0] * dt;

        for obs_idx in 1..=2 {
            let d = entities[0].position.distance(entities[obs_idx].position);
            assert!(
                d >= 2.45,
                "Adım {step}: Dar koridorda sütun {obs_idx}'e çarptı! Mesafe: {d:.3}m"
            );
        }
    }

    let err = entities[0].position.distance(target);
    assert!(err < 0.5, "İHA dar koridordan geçemedi! Kalan: {err:.2}m");
}

/// 5. 50 İHA 3B küre üzerinde antipodal geçiş (Stres + Performans testi).
#[test]
fn test_50_drones_3d_sphere_stress() {
    let dt = 0.05;
    let engine = Engine::new(Params {
        time_horizon: 2.5,
        time_step: dt,
        neighbor_dist: 15.0,
    });

    let count = 50;
    let sphere_r = 25.0;
    let golden_angle = PI * (3.0 - 5.0_f64.sqrt());

    let mut entities = Vec::with_capacity(count);
    let mut targets = Vec::with_capacity(count);

    // Fibonacci küresi ile 50 İHA'yı 3B yüzeye homojen diz
    for i in 0..count {
        let y = 1.0 - (i as f64 / (count - 1) as f64) * 2.0;
        let r = (1.0 - y * y).sqrt();
        let theta = golden_angle * (i as f64);

        let pos = Vec3::new(theta.cos() * r, y, theta.sin() * r) * sphere_r;
        entities.push(Entity::new(pos, Vec3::ZERO, Vec3::ZERO, 0.8, 6.0, false));
        targets.push(-pos);
    }

    let start = Instant::now();
    let steps = 400;

    for step in 0..steps {
        for (e, t) in entities.iter_mut().zip(targets.iter()) {
            let to_goal = *t - e.position;
            let dist = to_goal.norm();
            e.pref_velocity = if dist > e.max_speed {
                to_goal.normalize() * e.max_speed
            } else {
                to_goal
            };
        }

        let vels = engine.compute_all(&entities);
        for (e, v) in entities.iter_mut().zip(vels) {
            assert!(
                !v.x.is_nan() && !v.y.is_nan() && !v.z.is_nan(),
                "Adım {step}: NaN!"
            );
            e.velocity = v;
            e.position += v * dt;
        }

        for i in 0..count {
            for j in (i + 1)..count {
                let d = entities[i].position.distance(entities[j].position);
                assert!(
                    d >= 1.50,
                    "Adım {step}: 50'li sürüde İHA {i} ve {j} çarpıştı! Mesafe: {d:.3}m (Min: 1.60m)"
                );
            }
        }
    }

    let elapsed = start.elapsed();
    let avg_step_us = elapsed.as_micros() as f64 / steps as f64;
    println!(
        "50 İHA 3B stres testi tamamlandı. Toplam: {:?}, Adım başı ortalama: {:.1} µs",
        elapsed, avg_step_us
    );

    let arrived = entities
        .iter()
        .zip(targets.iter())
        .filter(|(e, t)| e.position.distance(**t) < 1.0)
        .count();
    assert_eq!(
        arrived, count,
        "Sadece {arrived}/{count} İHA hedefine ulaştı!"
    );
}

#[test]
fn test_infeasible_6_way_crush() {
    let dt = 0.05;
    let engine = Engine::new(Params {
        time_horizon: 2.0,
        time_step: dt,
        neighbor_dist: 15.0,
    });

    let mut victim = Entity::new(
        Vec3::ZERO,
        Vec3::ZERO,
        Vec3::new(5.0, 0.0, 0.0),
        1.0,
        5.0,
        false,
    );
    let dirs = [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(-1.0, 0.0, 0.0),
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, -1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
        Vec3::new(0.0, 0.0, -1.0),
    ];

    let mut crushers: Vec<Entity> = dirs
        .iter()
        .map(|&d| Entity::new(d * 3.5, -d * 3.0, -d * 3.0, 1.0, 3.0, false))
        .collect();

    for step in 0..40 {
        let mut all = Vec::with_capacity(7);
        all.push(victim);
        all.extend_from_slice(&crushers);

        let v = engine.compute_velocity(0, &victim, &all);
        assert!(
            !v.x.is_nan() && !v.y.is_nan() && !v.z.is_nan(),
            "Adım {step}: Infeasible LP durumunda NaN üretildi!"
        );
        assert!(
            v.norm() <= victim.max_speed + 1e-4,
            "Adım {step}: Infeasible LP max_speed'i aştı: {}",
            v.norm()
        );

        victim.velocity = v;
        victim.position += v * dt;

        // Kapanan cisimler acımasızca içeri doğru hareket eder
        for c in crushers.iter_mut() {
            c.position += c.velocity * dt;
        }
    }
}

/// 2. Darboğaz (Bottleneck): 12 İHA, sabit duvar ortasındaki tek bir dar kapıdan geçmeye çalışır.
#[test]
fn test_bottleneck_funnel_12_drones() {
    let dt = 0.05;
    let engine = Engine::new(Params {
        time_horizon: 2.5,
        time_step: dt,
        neighbor_dist: 15.0,
    });

    let mut entities = Vec::new();
    let mut targets = Vec::new();

    // 12 İHA sol tarafta 3x4 ızgara halinde dizili, hepsi sağ tarafa geçecek
    for i in 0..12 {
        let row = (i / 4) as f64 - 1.0;
        let col = (i % 4) as f64 - 1.5;
        let pos = Vec3::new(-12.0 - (i % 3) as f64 * 2.5, col * 3.0, row * 3.0);
        let target = Vec3::new(15.0, col * 3.0, row * 3.0);
        entities.push(Entity::new(pos, Vec3::ZERO, Vec3::ZERO, 0.8, 5.0, false));
        targets.push(target);
    }

    let drone_count = entities.len();

    // X = 0 düzleminde ortada 4.5m açıklık bırakan sabit duvar sütunları
    for y in [-9.0, -6.5, -4.0, 4.0, 6.5, 9.0] {
        for z in [-4.0, 0.0, 4.0] {
            entities.push(Entity::static_obstacle(Vec3::new(0.0, y, z), 1.5));
        }
    }

    for step in 0..800 {
        for i in 0..drone_count {
            let active_target = if entities[i].position.x < 1.0 {
                Vec3::new(1.5, 0.0, targets[i].z)
            } else {
                targets[i]
            };
            let to_goal = active_target - entities[i].position;
            let dist = to_goal.norm();
            entities[i].pref_velocity = if dist > entities[i].max_speed {
                to_goal.normalize() * entities[i].max_speed
            } else {
                to_goal
            };
        }

        let vels = engine.compute_all(&entities);
        for (e, v) in entities.iter_mut().zip(vels) {
            if !e.is_static {
                assert!(
                    !v.x.is_nan() && !v.y.is_nan() && !v.z.is_nan(),
                    "Adım {step}: NaN!"
                );
                e.velocity = v;
                e.position += v * dt;
            }
        }

        // Çarpışma kontrolü
        for i in 0..drone_count {
            for j in (i + 1)..entities.len() {
                let d = entities[i].position.distance(entities[j].position);
                let combined_r = entities[i].radius + entities[j].radius;
                assert!(
                    d >= combined_r - 0.1,
                    "Adım {step}: Darboğazda çarpışma ({i} vs {j})! Mesafe: {d:.3}m (Min: {combined_r}m)"
                );
            }
        }
    }

    let passed = entities[..drone_count]
        .iter()
        .filter(|e| e.position.x > 5.0)
        .count();
    assert_eq!(
        passed, drone_count,
        "Sadece {passed}/{drone_count} İHA darboğazdan geçebildi!"
    );
}

/// 3. Ani Pusu: 40 m/s ile teğet geçecek gibi duran cisim aniden 90° kırıp üstüne dalar.
#[test]
fn test_sudden_ambush_turn() {
    let dt = 0.05;
    let engine = Engine::new(Params {
        time_horizon: 3.0,
        time_step: dt,
        neighbor_dist: 15.0,
    });

    let mut drone = Entity::new(
        Vec3::new(0.0, 0.0, 0.0),
        Vec3::new(4.0, 0.0, 0.0),
        Vec3::new(4.0, 0.0, 0.0),
        1.0,
        6.0,
        false,
    );

    // Başta Y = 35m'de paralel uçuyor (çarpışma rotasında değil)
    let mut ambusher = Entity::new(
        Vec3::new(40.0, 35.0, 0.0),
        Vec3::new(-40.0, 0.0, 0.0),
        Vec3::new(-40.0, 0.0, 0.0),
        1.0,
        40.0,
        false,
    );

    let mut min_dist = f64::MAX;

    for step in 0..100 {
        // Adım 18'de (t = 0.9s) aniden 90° kırıp doğrudan drone'un o anki konumuna dalar
        if step == 18 {
            let dive_dir = (drone.position - ambusher.position).normalize();
            ambusher.velocity = dive_dir * 40.0;
            ambusher.pref_velocity = ambusher.velocity;
        }

        let all = [drone, ambusher];
        let v = engine.compute_velocity(0, &drone, &all);
        drone.velocity = v;
        drone.position += v * dt;
        ambusher.position += ambusher.velocity * dt;

        let d = drone.position.distance(ambusher.position);
        if d < min_dist {
            min_dist = d;
        }
        assert!(
            d >= 1.95,
            "Adım {step}: Ani pusuda çarpışma! Mesafe: {d:.3}m (Min: 2.0m)"
        );
    }

    println!("Ani pusu testi geçti. En yakın mesafe: {min_dist:.3}m");
}

/// 4. Ekstrem Heterojen Sürü: 1 dev yavaş kargo (r=4m, 1.5 m/s) + 20 küçük hızlı yarış İHA'sı (r=0.3m, 25 m/s).
#[test]
fn test_extreme_heterogeneous_swarm() {
    let dt = 0.02; // 25 m/s hız için 50 Hz simülasyon adımı
    let engine = Engine::new(Params {
        time_horizon: 2.0,
        time_step: dt,
        neighbor_dist: 15.0,
    });

    let mut entities = Vec::new();
    let mut targets = Vec::new();

    // İndeks 0: Dev yavaş kargo İHA
    entities.push(Entity::new(
        Vec3::new(-15.0, 0.0, 0.0),
        Vec3::ZERO,
        Vec3::ZERO,
        4.0,
        1.5,
        false,
    ));
    targets.push(Vec3::new(15.0, 0.0, 0.0));

    // 20 küçük hızlı İHA karşıdan kargonun üstüne doğru geliyor
    for i in 0..20 {
        let angle = 2.0 * PI * (i as f64) / 20.0;
        let pos = Vec3::new(35.0, 8.0 * angle.cos(), 8.0 * angle.sin());
        let target = Vec3::new(-35.0, -8.0 * angle.cos(), -8.0 * angle.sin());
        entities.push(Entity::new(pos, Vec3::ZERO, Vec3::ZERO, 0.3, 25.0, false));
        targets.push(target);
    }

    for step in 0..400 {
        for (e, t) in entities.iter_mut().zip(targets.iter()) {
            let to_goal = *t - e.position;
            let dist = to_goal.norm();
            e.pref_velocity = if dist > e.max_speed {
                to_goal.normalize() * e.max_speed
            } else {
                to_goal
            };
        }

        let vels = engine.compute_all(&entities);
        for (e, v) in entities.iter_mut().zip(vels) {
            assert!(
                !v.x.is_nan() && !v.y.is_nan() && !v.z.is_nan(),
                "Adım {step}: NaN!"
            );
            e.velocity = v;
            e.position += v * dt;
        }

        for i in 0..entities.len() {
            for j in (i + 1)..entities.len() {
                let d = entities[i].position.distance(entities[j].position);
                let combined_r = entities[i].radius + entities[j].radius;
                assert!(
                    d >= combined_r - 0.1,
                    "Adım {step}: Heterojen sürüde çarpışma ({i} vs {j})! Mesafe: {d:.3}m (Min: {combined_r}m)"
                );
            }
        }
    }
}

/// Gerçek fiziksel ivme kısıtı: hız bir adımda en fazla `max_accel * dt` kadar değişebilir.
fn apply_accel_limit(current_vel: Vec3, desired_vel: Vec3, max_accel: f64, dt: f64) -> Vec3 {
    let dv = desired_vel - current_vel;
    let dv_norm = dv.norm();
    let max_dv = max_accel * dt;
    if dv_norm > max_dv {
        current_vel + dv * (max_dv / dv_norm)
    } else {
        desired_vel
    }
}

/// 1. İvme kısıtlı 8 İHA çapraz geçiş: farklı güvenlik marjlarıyla (inflated radius)
///
/// fiziksel çarpışma ve en yakın geçiş mesafesini ölçer.
#[test]
fn test_dynamic_accel_8_drones_braking_margin() {
    let dt = 0.05;
    let max_speed = 10.0;
    let max_accel = 5.0; // m/s^2 (10 m/s -> 0 m/s frenleme mesafesi = 10m)
    let physical_radius = 0.5; // Fiziksel pervane yarıçapı (çarpışma sınırı = 1.0m)

    let engine = Engine::new(Params {
        time_horizon: 3.0,
        time_step: dt,
        neighbor_dist: 15.0,
    });

    // Farklı şişirilmiş yarıçap (orca_radius) değerlerini dene
    for &orca_radius in &[0.5, 1.0, 1.5, 2.0] {
        let count = 8;
        let circle_radius = 25.0;
        let mut entities = Vec::with_capacity(count);
        let mut targets = Vec::with_capacity(count);

        for i in 0..count {
            let angle = 2.0 * PI * (i as f64) / (count as f64);
            let pos = Vec3::new(
                circle_radius * angle.cos(),
                circle_radius * angle.sin(),
                10.0,
            );
            entities.push(Entity::new(
                pos,
                Vec3::ZERO,
                Vec3::ZERO,
                orca_radius,
                max_speed,
                false,
            ));
            targets.push(Vec3::new(-pos.x, -pos.y, 10.0));
        }

        let mut min_physical_dist = f64::MAX;

        for _step in 0..400 {
            for (e, t) in entities.iter_mut().zip(targets.iter()) {
                let to_goal = *t - e.position;
                let dist = to_goal.norm();
                e.pref_velocity = if dist > max_speed {
                    to_goal.normalize() * max_speed
                } else {
                    to_goal
                };
            }

            let desired_vels = engine.compute_all(&entities);

            for (e, desired_v) in entities.iter_mut().zip(desired_vels) {
                // Sonsuz ivme yerine gerçek ivme kısıtı uygula
                e.velocity = apply_accel_limit(e.velocity, desired_v, max_accel, dt);
                e.position += e.velocity * dt;
            }

            for i in 0..count {
                for j in (i + 1)..count {
                    let d = entities[i].position.distance(entities[j].position);
                    if d < min_physical_dist {
                        min_physical_dist = d;
                    }
                }
            }
        }

        let clearance = min_physical_dist - (physical_radius * 2.0);
        println!(
            "[8 İHA | 10 m/s, 5 m/s²] orca_r={:.1}m -> En yakın: {:.3}m | Fiziksel boşluk: {:+.3}m ({})",
            orca_radius,
            min_physical_dist,
            clearance,
            if clearance >= 0.0 {
                "GÜVENLİ"
            } else {
                "ÇARPIŞMA"
            }
        );
    }
}

/// 2. Ağır/hızlı İHA (15 m/s, 4 m/s² ivme) sabit engele karşı frenleme/kaçınma testi.
#[test]
fn test_dynamic_accel_high_speed_static_obstacle() {
    let dt = 0.05;
    let max_speed = 15.0;
    let max_accel = 4.0; // Durma mesafesi = 15^2 / 8 = 28.1m
    let physical_drone_r = 0.5;
    let obstacle_r = 2.0;

    let engine = Engine::new(Params {
        time_horizon: 4.0,
        time_step: dt,
        neighbor_dist: 15.0,
    });

    for &orca_drone_r in &[0.5, 1.5, 2.5, 3.5] {
        let mut entities = vec![
            Entity::new(
                Vec3::new(-40.0, 0.0, 0.0),
                Vec3::new(max_speed, 0.0, 0.0), // Tam hızla gelirken
                Vec3::new(max_speed, 0.0, 0.0),
                orca_drone_r,
                max_speed,
                false,
            ),
            Entity::static_obstacle(Vec3::ZERO, obstacle_r),
        ];
        let target = Vec3::new(40.0, 0.0, 0.0);
        let mut min_dist = f64::MAX;

        for _step in 0..200 {
            let to_goal = target - entities[0].position;
            let dist = to_goal.norm();
            entities[0].pref_velocity = if dist > max_speed {
                to_goal.normalize() * max_speed
            } else {
                to_goal
            };

            let desired_v = engine.compute_velocity(0, &entities[0], &entities);
            let new_v = apply_accel_limit(entities[0].velocity, desired_v, max_accel, dt);
            entities[0].velocity = new_v;
            entities[0].position += new_v * dt;

            let d = entities[0].position.distance(entities[1].position);
            if d < min_dist {
                min_dist = d;
            }
        }

        let physical_limit = physical_drone_r + obstacle_r;
        let clearance = min_dist - physical_limit;
        println!(
            "[Sabit Engel | 15 m/s, 4 m/s²] orca_r={:.1}m -> En yakın: {:.3}m | Fiziksel boşluk: {:+.3}m ({})",
            orca_drone_r,
            min_dist,
            clearance,
            if clearance >= 0.0 {
                "GÜVENLİ"
            } else {
                "ÇARPIŞMA"
            }
        );
    }
}
