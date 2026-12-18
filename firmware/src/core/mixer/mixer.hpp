#pragma once

namespace blimp::mixer {

// Оси управления, нормализованы к [-1, 1].
// forward — тяга вперёд/назад (моторы с реверсом).
struct Axes {
    float forward = 0.0f;
    float roll = 0.0f;
    float pitch = 0.0f;
    float yaw = 0.0f;
};

// Смешивание осей в команды моторов:
//   motor[i] = Σ coeff[i][j] * axis[j], затем constrain [-1, 1].
// Выход bidirectional (±1) — моторы с реверсом через DShot.
// Матрица — параметры (см. docs/architecture.md, модуль mixer).
class Mixer {
public:
    static constexpr int kMotors = 4;
    static constexpr int kAxes = 4;

    // Порядок осей в строке матрицы: forward, roll, pitch, yaw.
    void set_matrix(const float coeff[kMotors][kAxes]);
    void get_matrix(float coeff[kMotors][kAxes]) const;

    void mix(const Axes &in, float out[kMotors]) const;

private:
    // Матрица смешивания по умолчанию — геометрия из sim/physics:
    // моторы 0..3 = передний-левый, передний-правый, задний-левый, задний-правый;
    // тяга вдоль +x (forward) на все моторы, рыскание — рычагом по y:
    // правая пара (1,3) даёт +yaw, левая (0,2) — −yaw. Крен/тангаж этой
    // геометрией не управляются (тяга в плоскости корпуса) — нули честные.
    // Меняется через set_matrix (тесты/конфигурация борта).
    float coeff_[kMotors][kAxes] = {
        {1.0f, 0.0f, 0.0f, -1.0f},  // M0 передний-левый
        {1.0f, 0.0f, 0.0f, 1.0f},   // M1 передний-правый
        {1.0f, 0.0f, 0.0f, -1.0f},  // M2 задний-левый
        {1.0f, 0.0f, 0.0f, 1.0f},   // M3 задний-правый
    };
};

}  // namespace blimp::mixer
