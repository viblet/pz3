# ПЗ 3: CCD и multi-rate (2D, круги и неподвижные AABB)

Зависимости: Visual Studio 2022 («Разработка классических приложений на C++», компонент vcpkg), SDL2 (ставится сама по vcpkg.json).

1. Распакуйте проект в путь без кириллицы.
2. В VS: Tools → Command Line → Developer PowerShell, в папке проекта один раз:

       vcpkg integrate install
       vcpkg x-update-baseline --add-initial-baseline

3. Откройте pz3.sln, выберите Release | x64, Build → Build Solution.
4. Запуск: правый клик по sim (или bench) → Set as Startup Project → Ctrl+F5.

Клавиши: 1 дискретный 60 Гц, 2 CCD, 3 multi-rate; R перезапуск; Space пауза;
N один шаг; ↑/↓ скорость снаряда; E коэффициент восстановления; H 60/120 Гц.
(При 120 Гц быстрые тела в multi-rate считаются на 480 Гц.)
