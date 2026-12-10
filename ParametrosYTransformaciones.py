
import numpy as np

# 1. PARAMETROS GEOMETRICOS

r = 0.033               # Radio de las ruedas [m]
L = 0.160               # Separacion entre ruedas [m]
b_r = 0.018             # Ancho de las ruedas [m]

# 2. PARAMETROS DINAMICOS

m_c = 0.82573504        # Masa del cuerpo [kg]
m_r = 0.02849894        # Masa de cada rueda [kg]
m = 1.00173292          # Masa total del robot [kg]

I_cz = 2.0064271e-3     # Inercia del cuerpo respecto a Z [kg*m^2]
I_r = 2.0712558e-5      # Inercia axial de cada rueda [kg*m^2]

# 3. LIMITES DE VELOCIDAD

v_max = 0.22            # Velocidad lineal maxima [m/s]
w_max = 2.84            # Velocidad angular maxima [rad/s]

# 4. PARAMETROS DE SIMULACION

dt_sim = 0.01           # Paso maximo de integracion de Gazebo [s]

# 5. POSICION RELATIVA DE LOS SISTEMAS DE REFERENCIA

h_c = 0.010             # Altura del cuerpo respecto a la base [m]

# 6. MATRICES DE TRANSFORMACION HOMOGENEA

# O_T_B: Base respecto al sistema global
def T_OB(x, y, theta):

    c = np.cos(theta)
    s = np.sin(theta)

    return np.array([
        [c, -s, 0, x],
        [s,  c, 0, y],
        [0,  0, 1, 0],
        [0,  0, 0, 1]
    ])


# B_T_C: Cuerpo respecto a la base
T_BC = np.array([
    [1, 0, 0, 0],
    [0, 1, 0, 0],
    [0, 0, 1, h_c],
    [0, 0, 0, 1]
])


# O_T_C: Cuerpo respecto al sistema global
def T_OC(x, y, theta):

    return T_OB(x, y, theta) @ T_BC
