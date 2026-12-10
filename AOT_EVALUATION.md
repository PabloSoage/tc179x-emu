# Evaluación de Recompilación Estática Nativa (AOT: TriCore -> x86-64)

## 1. Resumen Ejecutivo

Con el JIT por bloques básicos actual (`crates/tricore-jit`) compilado con PGO y `-C target-cpu=native`, el emulador ya supera el objetivo de tiempo real (180 MHz) manteniendo exactitud bit-a-bit:

- **Bench A (P1104):** **188.2 M/s** en 200M pasos (incluyendo parseo `.hex`) y **210.2 M/s** en estado estacionario (`600M - 200M`, **1.17x tiempo real**).
- **Bench B (P1104 + rueda fónica/leva):** **171.1 M/s** en 200M pasos y **190.7 M/s** en estado estacionario (**1.06x tiempo real**).

La recompilación estática nativa (**AOT**, traduciendo el binario TriCore a C, LLVM IR o x86-64 antes de la ejecución) es viable y podría llevar el rendimiento hasta el entorno de **350–500 M/s** (2x–2.8x tiempo real) manteniendo el mismo bus de periféricos, pero introduce retos arquitectónicos específicos del TC1797 (especialmente **PSPR** y la **exactitud de ciclo**) que aconsejan un diseño **híbrido** apoyado en `tricore-jit` en lugar de un traductor AOT puro.

---

## 2. Techo Teórico según la Ley de Amdahl (Datos Medidos)

En el perfilado `perf` de la línea base (Bench B, 60M pasos, `PERF_LOG.md`):
- **CPU TriCore + fetch/decode + bus fast-path / CSA:** ~**78%** del tiempo total.
- **PCP (`Machine::pcp_step` + `Pcp::save`):** ~**6.5%**.
- **Periféricos y slow bus (`arbitration_fresh`, `gpta_tick`, `read8_slow`, `write8_slow`, `word`):** ~**6.3%**.

Tras introducir `tricore-jit`, los contadores `perf stat` en WSL muestran:
- **Bench A:** de `212.5` a **`87.4` instrucciones x86/paso** (-2.43x).
- **Bench B:** de `215.9` a **`93.2` instrucciones x86/paso** (-2.32x).

Al haberse comprimido la parte CPU más de 2.4x, el ~12.8% original de **PCP + periféricos + despacho de eventos** pasa a pesar alrededor de **25–30%** del tiempo total en el estado actual.

Un compilador AOT con backend optimizador (LLVM / Cranelift / C + clang/gcc) reduciría todavía más la parte CPU (estimado **~20–35 instrucciones x86/paso** frente a las ~87–93 actuales), pero **no puede acelerar por sí solo** `gpta_tick`, `arbitration_fresh` ni los accesos a registros periféricos (`read*_slow`/`write*_slow`):

| Escenario | Techo estimado | Cuello de botella dominante |
|---|---:|---|
| **JIT por bloques básicos actual (PGO + native)** | **190–210 M/s** | Carga/almacén de `Cpu` por bloque, cálculo de flags `PSW` por instrucción, ~25–30% periféricos/PCP |
| **AOT TriCore + periféricos/PCP actuales en Rust** | **350–500 M/s** | `gpta_tick`, `arbitration_fresh`, `pcp_step` y salidas a bus lento |
| **AOT TriCore + AOT PCP CMEM + simplificación de tick periférico** | **550–750 M/s** | Latencia de memoria DSPR/PFLASH y sincronización exacta de eventos por ciclo |

---

## 3. Dónde supera AOT al JIT por bloques básicos

1. **Asignación de registros SSA entre bloques:**
   - Nuestro JIT por bloques básicos carga y guarda `Cpu.d[0..15]` y `Cpu.a[0..15]` contra memoria dentro de cada bloque. Un compilador AOT a nivel de función mantiene los registros calientes de TriCore directamente en registros x86-64 (`rax..r15`) a través de bucles completos.
2. **Eliminación de flags muertos en `PSW`:**
   - La mayoría de instrucciones ALU actualizan `PSW.{C, V, SV, AV, SAV}`. Los bits no sticky (`C`, `V`, `AV`) suelen sobrescribirse en la siguiente instrucción aritmética sin haberse leído nunca. Con análisis de vida (liveness) en SSA, LLVM/Cranelift elimina el ~70–80% de esas actualizaciones de `PSW`, conservando intactos `SV`/`SAV` (sticky) solo donde haga falta o al salir del bloque.
3. **Plegado de direcciones constantes y desenrollado de bucles:**
   - Secuencias frecuentes como `MOVH.A` + `LEA` / `ADDI` hacia DSPR (`0xD000_xxxx`) o PFLASH (`0x80xx_xxxx`) se resuelven en compilación a un desplazamiento fijo sobre el puntero base correspondiente, evitando consultar `PageTables` (`read_ptrs`/`write_ptrs`) en accesos estáticamente demostrables dentro de RAM/Flash.
4. **Cero latencia de compilación en frío:**
   - En Bench A (200M), el coste de compilar ~50k bloques explica la diferencia entre **188.2 M/s** (total 200M) y **210.2 M/s** (estado estacionario). En AOT ese coste se paga una sola vez antes de ejecutar.

---

## 4. Retos Críticos del TC1797 / EDC17CP44 para Bit-Exactitud en AOT

1. **Ejecución dinámica en PSPR (`0xC000_0000..0xC000_A000`, 21.3% del total):**
   - El perfil dinámico mostró que el **21.3%** de las instrucciones ejecutadas residen en PSPR, que se copia desde PFLASH durante el arranque e incluso mezcla código y datos en las mismas páginas de 8 KB (razón por la cual tuvimos que usar invalidación por líneas de 64 bytes en `tricore-jit`).
   - Un traductor AOT puramente estático sobre PFLASH **no ve el código de PSPR** a menos que:
     - analice las tablas de inicialización/copia del firmware, o
     - capture un snapshot de PSPR tras el arranque inicial y valide en runtime un hash de la línea de 64 bytes antes de entrar a código AOT en PSPR.
2. **Saltos indirectos y CSA (`JI`, `CALLI`, `RET`, `RFE`, `BISR`):**
   - Los punteros a función (`JI` / `CALLI`) y retornos tras manipulación de contextos (`PCXI` / CSA) pueden apuntar a cualquier dirección válida de PFLASH o PSPR. Se necesita una tabla de despacho (`pc -> fn_ptr`) similar a `block_table`, y que cualquier destino no compilado en AOT pueda caer de forma transparente al JIT o al intérprete.
3. **Exactitud de ciclo, `remaining`, `recent_pcs` y bus lento:**
   - Para mantener bit-exactitud (`dspr`, `pram`, `report`), cada salida hacia periféricos (`read*_slow`/`write*_slow`), `ENABLE`/`MTCR` (que pueden disparar interrupciones inmediatas) o agotamiento del presupuesto de pasos (`remaining`) debe materializar el estado exacto de `Cpu` (`PC`, `PSW`, registros y `executed`).
   - Además, `quiet_lane` reserva los últimos `ring.len()` pasos para poblar `recent_pcs`. Eso obliga a insertar chequeos de presupuesto en cabeceras de bucle y transiciones de bloque, limitando parcialmente optimizaciones agresivas de LLVM que reordenarían efectos visibles.
4. **Restricción de repositorio (Regla N9):**
   - No se puede incluir en el repositorio ningún código generado a partir de volcados propietarios de ECU. La herramienta AOT debe ser un generador genérico ejecutado por el usuario localmente (por ejemplo, `tc179x aot --flash imagen.hex --out cache.dll/.so`).

---

## 5. Arquitectura Híbrida Recomendada y Veredicto

En lugar de reemplazar el emulador por un binario AOT cerrado (muy frágil ante código en PSPR o excepciones/trampas en mitad de bloque), la arquitectura óptima es **AOT híbrido por función/región acoplado a `JitBus`**:

1. **Etapa previa (`tc179x aot`):**
   - Desensambla las funciones alcanzables en PFLASH (y opcionalmente un snapshot de PSPR), genera LLVM IR o C99 con exactamente la misma ABI de salida que `tricore-jit` (`ExitReason`: `Budget`, `SlowRead`, `SlowWrite`, `Interp`, `Indirect`, `Halt`), y compila una librería dinámica local (`.dll` / `.so`).
2. **Carga en tiempo de ejecución:**
   - Al iniciar `Machine`, si existe el `.dll`/`.so` coincidente con el hash del flash, se precargan las entradas de `block_table` con los punteros nativos AOT.
   - Si el flujo salta a una dirección no cubierta (código nuevo en PSPR, línea invalidada por escritura o instrucción de sistema), el sistema cae de forma transparente a `tricore-jit` y al intérprete sin romper la exactitud bit-a-bit.

### Veredicto
- **Para el objetivo de tiempo real (180 MHz):** `tricore-jit` + PGO ya lo cumple y supera (**210.2 M/s** en Bench A y **190.7 M/s** en Bench B en estado estacionario) con un diseño autocontenido sin dependencias externas ni pasos previos de compilación por firmware.
- **Cuándo invertir en AOT:** solo si el caso de uso pasa a requerir ejecución muy por encima de tiempo real (**350–500+ M/s**, p.ej. campañas largas de fuzzing, búsqueda de calibración o simulación masiva de ciclos de conducción), y en ese caso implementándolo como capa híbrida sobre el `JitBus` y fallback ya verificados.
