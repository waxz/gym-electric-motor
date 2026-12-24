"""Commercial motor datasheet values (read 2026-12-24) used by ch03_commercial.py and ch03_plots.py.
'pp' = phase to phase. Sources are given per entry."""

SHEETS = {
    # maxon EC 45 flat 70 W, part numbers 651614 (24 V) and 651616 (48 V); maxon catalog page 299 (March 2021),
    # https://www.maxongroup.com/medias/sys_master/root/8882563186718/EN-21-299.pdf
    "maxon EC45 flat 70W 24V": dict(V=24, N=1, n0=5600, I0=0.270, n_nom=4750, T_nom=0.134, I_nom=3.29, T_stall=1.690,
                                    I_stall=42, eta_max=0.849, R_pp=0.573, L_pp=0.301e-3, Kt=0.0404, Kv=236,
                                    tau_m=6.35e-3, J=181e-7, p=8, Kt_side="motor"),
    "maxon EC45 flat 70W 48V": dict(V=48, N=1, n0=5580, I0=0.135, n_nom=4750, T_nom=0.112, I_nom=1.41, T_stall=1.260,
                                    I_stall=16, eta_max=0.826, R_pp=3.070, L_pp=1.210e-3, Kt=0.0808, Kv=118,
                                    tau_m=8.51e-3, J=181e-7, p=8, Kt_side="motor"),
    # CubeMars AK80-9 KV100 product page, https://www.cubemars.com/goods.php?id=982 (no-load and rated speeds at the
    # output; Kt side not stated; inertia 607 g cm^2, side not stated)
    "CubeMars AK80-9 KV100": dict(V=48, N=9, n0=533, n_nom=390, T_nom=9.0, I_nom=10.3, T_peak=18.0, I_peak=22.3,
                                  R_pp=0.170, L_pp=57e-6, Kt=0.105, Kv=100, Ke_krpm=10.5, Km=0.25, tau_m=0.94e-3,
                                  tau_e=0.34e-3, J=607e-7, p=21, Kt_side="unstated"),
    # MyActuator RMD-X V2 Series Product Manual (RMD-X8 PRO V2 1:9, A00085; RMD-X8 V2 1:9, A00083),
    # https://cdn.robotshop.com/media/M/Mya/RBC-Mya-19/pdf/RMD-X%20V2%20Series%20Product%20Manual.pdf
    # ("Resistance" unlabeled, wye connection; Kt in N m/A at the output)
    "MyActuator RMD-X8 PRO V2": dict(V=48, N=9, n0=160, n_nom=122, T_nom=13.0, I_nom=5.0, P_nom=166, R=0.54,
                                     L_pp=0.28e-3, Kt=2.60, Kv=30, J=3400e-7, p=21, Kt_side="output"),
    "MyActuator RMD-X8 V2": dict(V=48, N=9, n0=215, n_nom=170, T_nom=9.0, I_nom=4.3, P_nom=160, R=0.40,
                                 L_pp=0.22e-3, Kt=2.09, Kv=40, J=2600e-7, p=21, Kt_side="output"),
    # Unitree GO-M8010-6, https://unitree.com/go1/motor and manual v1.2 (2022.09): no R, L or pole pairs published
    "Unitree GO-M8010-6": dict(V=24, N=6.33, w_max_out=30.0, T_peak=23.7, I_peak=40.0, Kt=0.63895, Kt_side="unstated"),
}
