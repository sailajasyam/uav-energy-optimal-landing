# UAV Energy-Optimal Precision Landing

A modular **MATLAB** framework for **minimum-energy UAV landing trajectory generation** with **Cheeseman–Bennett ground-effect thrust compensation**.

---

## 1. Module & I/O Specification

| Module | File | Method / Formulation | Inputs (`in`) | Outputs (`out`) |
| :--- | :--- | :--- | :--- | :--- |
| **Optimal Profile** | `src/optimal_landing_profile.m` | Minimum-energy cubic/quartic descent | $z_0, v_{z0}, T_{\text{land}}, \Delta t$ | $t, z(t), v_z(t), a_z(t)$ |
| **Ground Effect** | `src/ground_effect_model.m` | $T_{\text{IGE}} / T_{\text{OGE}} = [1 - (R/4z)^2]^{-1}$ | Altitude $z$, rotor radius $R$ | Thrust scale factor |
| **Landing Demo** | `scripts/run_landing_demo.m` | Closed-loop precision touchdown | — | Altitude, velocity & thrust plots |

---

## 2. Run Command (MATLAB)

```matlab
run('scripts/run_landing_demo.m')
```

## License
MIT License — **Sailaja Kolluru** ([@sailajasyam](https://github.com/sailajasyam)).
