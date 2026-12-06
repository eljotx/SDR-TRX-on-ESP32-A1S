W tej wersji oprogramowania mieszacz Tayloe jest sterowany sygnałami heterodyny formowanymi za pomocą układów 74ACT86 oraz 74ACT74. **Istotne** jest zastosowanie właśnie tych układów **(ACT)** ze względu na najlepsze własności czasowe ale również ze względu na **najlepsze dopasowanie poziomów logicznych do generatora si5351 z jednej strony i mieszacza fst3253 z drugiej strony**.

In this version of the software, the Tayloe mixer is controlled by heterodyne signals generated using 74ACT86 and 74ACT74 integrated circuits. The use of these specific chips **(ACT)** is **significant**, not only due to **their superior timing characteristics but also because they provide the best match for logic levels between the Si5351 generator on one side and the FST3253 mixer on the other**.

![solution idea](tayl_7486f0.jpg)

Istota rozwiązania polega na użyciu dwóch dzielników 7474 sterowanych z przesunięciem w fazie o 90 stopni. Zapewniają to dwa zespoły bramek 7486 działające dla tego samego sygnału wejściowego ale dla przeciwnych stanów logicznych wymuszanych funkcją ExclOR. Układ wymaga sterowania za pomocą sygnału o dwukrotnie większej częstotliwości niż sygnał odbiornika/nadajnika. **Oba tory sterowania mają "jednakową długość" ze względu na tą samą ilość elementów w ścieżce oraz są najlepiej zrównoważone ze względu na użycie układów z jednej fizycznej struktury scalonej**.
Jednocześnie, z układu znikają połączenia związane ze zmianą wstęgi w układzie formowania sygnału bo **funkcja ta została przeniesiona do oprogramowania**.

The essence of this solution lies in the use of two 7474 frequency dividers, driven with a 90-degree phase shift. This is achieved through two sets of 7486 gates, which operate on the same input signal but are subjected to opposing logic states enforced by an Exclusive-OR (ExclOR) function. The circuit requires a control signal with a frequency twice that of the receiver/transmitter signal. **Both control paths are of "equal length"—due to having the same number of components—and are optimally balanced, as they utilize circuits contained within a single physical integrated circuit package**.
At the same time, the connections associated with ribbon switching in the signal-forming circuit are removed from the system, as **this function has been moved to the software**.

![hardware v1_1 schema modification](schem_cor1.jpg)

![hardware v1_1 pcb modification](pcb_cor1.jpg)

Rysunki pokazują w jaki sposób należy zmodyfikować płytkę PCB w wersji 1_1 aby dopasować ją do idei rozwiązania. W tej wersji oprogramowania **zwory J3-J5 należy połączyć zgodnie ze schematem F0x2**.

The drawings show how the version 1_1 PCB should be modified to align with the proposed solution concept. In this software version, **jumpers J3–J5 must be connected according to the F0x2 schematic**.

![solution idea - option](tayl7486f1.jpg)

Ostatni rysunek pokazuje jak można dodatkowo zmodyfikować układ formowania sygnału hetrodyny przez regulację poziomu na wejściach bramek 7486 za pomocą potencjometru. Takie rozwiązanie pozwala na **lepsze tłumienie niepożadanej wstęgi bocznej**. Koniecznym warunkiem zastosowania tego rozwiązania jest separacja generatora si5351 oraz wejścia bramek za pomocą kondensatora. To rozwiązanie nie zostało opisane na powyższych rysunkach korekcyjnych i pozostawia się je jako dodatkową opcję. Rozwiązanie to zostanie włączone do wersji 2.0 PCB. Użyte w teście elementy to kondensator smd 0.1uF oraz potencjometr montażowy 4.7k.

The final drawing shows how the heterodyne signal-shaping circuit can be further modified by adjusting the signal levels at the inputs of the 7486 gates using a potentiometer. This approach allows for **better suppression of the unwanted sideband**. A prerequisite for implementing this modification is to decouple the Si5351 generator from the gate inputs using a capacitor. This configuration is not shown in the aforementioned correction drawings and is presented here as an optional feature. It will be incorporated into version 2.0 of the PCB. The components used in the test are a 0.1µF SMD capacitor and a 4.7k trimmer potentiometer.




