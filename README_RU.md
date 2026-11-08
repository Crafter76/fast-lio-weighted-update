# Взвешенное обновление в FAST-LIO

Попоинтовые веса измерений и робастные ядра для итеративного обновления
фильтра FAST-LIO — внутри `update_iterated_dyn_share_modified`, а не делением
ковариации на стороне вызова.

В штатном FAST-LIO все невязки point-to-plane равноправны: ковариация
`LASER_POINT_COV` (1e-3) — константа, и механизма понизить вес, отбросить или
робастифицировать отдельное измерение нет. Патч его добавляет:

* **попоинтовые веса** `w_i ∈ [0, 1]` в шкале обратной дисперсии
  (`R_i = R / w_i`), которые заполняет колбэк измерений;
* **робастные ядра** (Huber, Cauchy) по нормированным невязкам методом
  итеративно перевзвешенных наименьших квадратов (IRLS);
* **нулевой вес** исключает измерение из обновления (квадратичная форма, без
  особенности `1/w`);
* **совместимость по умолчанию**: пустой вектор весов воспроизводит исходное
  обновление, поэтому существующие конфигурации не меняются.

Патч затрагивает один файл — `include/IKFoM_toolkit/esekfom/esekfom.hpp`, и его
контекст одинаков в ветках `main` (ROS 1) и `ROS2`.

## Состав репозитория

```
patches/
  fastlio_weighted_update.patch              ядро: esekfom.hpp (ROS 1 и ROS 2)
  fastlio_weighted_update_demo_ros1.patch    демо-узел: /lidar_weight (ROS 1)
  fastlio_weighted_update_demo_ros2.patch    демо-узел: /lidar_weight (ROS 2)
  fastlio_ros2_cxx17.patch                   ветка ROS 2: -std=c++17 (Jazzy+)
docs/
  math.md                                    вывод формул
  ros2_migration.md                          заметки о переносе ROS 1 -> ROS 2
tests/
  test_weighted_update.cpp                   численные тесты против MAP
  run_tests.sh
```

## Основа

| Ветка | Коммит | Место в патче |
|---|---|---|
| `main` (ROS 1, catkin) | `7cc4175d` | `esekfom.hpp`, строка 1619 |
| `ROS2` (ROS 2, ament) | `cc3c9e8b` | `esekfom.hpp`, строка 1619 |

Файл `esekfom.hpp` в обеих ветках побайтово совпадает, поэтому ядро патча одно.

## Применение

```bash
# ROS 1
git clone --recursive https://github.com/hku-mars/FAST_LIO.git
cd FAST_LIO
git apply /путь/к/fastlio_weighted_update.patch
git apply /путь/к/fastlio_weighted_update_demo_ros1.patch   # необязательно
catkin_make -DCMAKE_BUILD_TYPE=Release

# ROS 2
git clone --recursive -b ROS2 https://github.com/hku-mars/FAST_LIO.git fast_lio_ros2
cd fast_lio_ros2
git apply /путь/к/fastlio_weighted_update.patch
git apply /путь/к/fastlio_weighted_update_demo_ros2.patch   # необязательно
git apply /путь/к/fastlio_ros2_cxx17.patch                  # нужно на Jazzy+
colcon build --symlink-install
```

Проверка без сборки:

```bash
git apply --check fastlio_weighted_update.patch
```

Флаг `--recursive` обязателен: `include/ikd-Tree` — git-подмодуль.

## Как задавать веса

Колбэк измерений FAST-LIO заполняет `dyn_share_datastruct`, в котором теперь
есть вектор весов:

```cpp
void h_share_model(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
{
    // ... сборка невязок и якобиана ...

    // По одному весу на каждую валидную точку, в диапазоне [0, 1].
    ekfom_data.weights = Eigen::Matrix<double, Eigen::Dynamic, 1>::Constant(
        effct_feat_num, channel_weight);
}
```

Здесь помещается любая политика: глобальный вес канала от детектора
деградации, понижение веса по сектору обзора, карта надёжности лучей или
функция дальности. Обновление умножает информационную матрицу измерения на
`w_i`; эффективное СКО равно `sigma_i = sigma / sqrt(w_i)`.

`w_i = 1` — штатный фильтр, `w_i = 0.25` удваивает СКО, `w_i = 0` убирает
точку. Нечисловые и отрицательные значения трактуются как ноль.

## Робастные ядра

```cpp
kf.set_robust_kernel(esekfom::ROBUST_KERNEL_HUBER, 1.345);   // или

kf.set_robust_kernel(esekfom::ROBUST_KERNEL_CAUCHY, 2.385);
```

Ядро применяется к нормированной невязке `z_i = |h_i| / sigma_i` на каждой
итерации (IRLS), поэтому реагирует и на грубые выбросы от динамических
объектов, и на ошибки ассоциации. Вес ядра умножается на априорный вес и не
превышает 1: робастный проход может только понижать вес.

## Демо-узел

Необязательные демо-патчи добавляют:

| Интерфейс | Тип | Смысл |
|---|---|---|
| `/lidar_weight` (подписка) | `std_msgs/Float32` | вес канала, ограничен [0, 1] |
| `mapping/robust_kernel` (ROS 1) / `mapping.robust_kernel` (ROS 2) | `int` | 0 нет, 1 Huber, 2 Cauchy |
| `mapping/robust_tuning` (ROS 1) / `mapping.robust_tuning` (ROS 2) | `double` | порог ядра в сигмах |

```bash
rostopic pub -1 /lidar_weight std_msgs/Float32 "data: 0.25"                  # ROS 1
ros2 topic pub --once /lidar_weight std_msgs/msg/Float32 "{data: 0.25}"      # ROS 2
```

Демо применяет вес ко всем невязкам скана одинаково. Попоинтовая политика —
это замена вызова `Constant` выше.

## Тесты

Численные тесты собираются против пропатченного заголовка и используют
23-мерное игрушечное состояние с тем же 12-столбцовым якобианом, что у
FAST-LIO. Модель линейна, поэтому итеративное обновление сводится к точному
MAP-решению, которое тест пересчитывает независимо средствами Eigen.

```bash
cd tests && ./run_tests.sh
# macOS с Boost из Homebrew:
CXXFLAGS="-I/opt/homebrew/include" ./run_tests.sh
```

Проверяется:

1. единичные веса воспроизводят невзвешенное обновление (1e-10);
2. дробные веса совпадают с MAP в форме усиления (`dof < n`);
3. ветка информационной формы (`dof > n`) совпадает с MAP;
4. `w_i = 0` исключает измерение; все нули сохраняют априор; NaN эквивалентен нулю;
5. Huber и Cauchy подавляют одиночный выброс в 50 сигм;
6. на чистых данных робастное ядро нейтрально.

Результат на встроенном примере: `|x - x_true|` = 12,59 (без ядра), 0,73
(Huber), 0,079 (Cauchy); 11 проверок, 0 ошибок.

## Где проверено

* **ROS 2 Jazzy**, Ubuntu 24.04, aarch64 (**Raspberry Pi 5**, 4 ядра): ветка
  ROS 2 с патчем собирается `colcon` против `livox_ros_driver2` (2 мин 10 с,
  4 воркера) и работает на записанном bag с Mid-360 на 10 Гц с живой темой
  `/lidar_weight` (см. `docs/verification.md`).
* macOS arm64 / clang, Eigen 5: численные тесты.
* Применяемость патчей проверена `git apply --check` на чистых клонах обеих
  веток.

## Связь веса с параметром s

Если политика задана как «СКО умножено на `s`» (как в экспериментах главы 4,
где шум лидарного фактора масштабировался на `s`), вес равен

```
w = 1 / s^2
```

потому что вес делит ковариацию, а не СКО: `R_eff = R / w = R s^2`.
Множитель `s = 10` соответствует `w = 0.01`.

## Ограничения

* Ядро патча меняет только обновление: оно не инжектирует деградации и не
  решает, когда понижать вес. Эта политика остаётся за вызывающей стороной.
* Робастные ядра пересчитывают веса по невязкам текущей линеаризации: Huber
  сохраняет выпуклость, Cauchy — редесцирующее ядро и, как обычно в IRLS,
  допускает локальные минимумы.
* Взвешенная ветка `dof > n` намеренно плотная; конфигурация `USE_sparse` в
  сборке FAST-LIO по умолчанию не задействована.
* Демо-патчи зависят от версии ROS, ядро — нет.

## Лицензия

Патч изменяет код под GPL-2.0 и распространяется по той же лицензии; см.
`LICENSE`.
