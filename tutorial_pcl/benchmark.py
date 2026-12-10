
import subprocess
import re
import csv
import statistics
from pathlib import Path

BASE = Path(__file__).resolve().parent

EXECUTABLE = BASE / "build/lidar_pipeline"
DATASET = BASE.parent / "data/cones"

files = sorted(DATASET.glob("*.pcd"))

results = []

def extract(text, label):
    match = re.search(
        rf"{re.escape(label)}:\s*([\d.]+)",
        text
    )

    if not match:
        raise ValueError(f"Campo ausente: {label}")

    return float(match.group(1))


print(f"Nuvens encontradas: {len(files)}\n")

if not files:
    raise SystemExit("Dataset vazio.")

for file in files:

    process = subprocess.run(
        [str(EXECUTABLE), str(file)],
        cwd=BASE,
        capture_output=True,
        text=True
    )

    if process.returncode != 0:
        print(f"ERRO: {file.name}")
        print(process.stderr)
        continue

    output = process.stdout

    try:
        row = {
            "arquivo": file.name,
            "pontos": int(extract(output, "Pontos validos")),
            "roi": int(extract(output, "Pontos apos ROI")),
            "obstaculos": int(extract(output, "Pontos sem chao")),
            "clusters": int(extract(output, "Clusters")),
            "cones": int(extract(output, "Cones candidatos")),
            "tempo_ms": extract(output, "Tempo de processamento")
        }

    except ValueError as error:
        print(f"ERRO: {file.name}: {error}")
        continue

    results.append(row)

    print(
        f"{file.name:20} | "
        f"Cones: {row['cones']:3} | "
        f"Tempo: {row['tempo_ms']:8.2f} ms"
    )

if not results:
    raise SystemExit("Nenhuma nuvem processada.")

with open(BASE / "benchmark.csv", "w", newline="") as file:

    writer = csv.DictWriter(
        file,
        fieldnames=results[0].keys()
    )

    writer.writeheader()
    writer.writerows(results)

times = [row["tempo_ms"] for row in results]
cones = [row["cones"] for row in results]

mean_time = statistics.mean(times)

print("\n===== RESULTADOS =====\n")

print(f"Nuvens processadas: {len(results)}/{len(files)}")
print(f"Falhas: {len(files) - len(results)}")

print(f"Tempo medio: {mean_time:.2f} ms")
print(f"Tempo mediano: {statistics.median(times):.2f} ms")
print(f"Tempo minimo: {min(times):.2f} ms")
print(f"Tempo maximo: {max(times):.2f} ms")
print(f"Desvio padrao: {statistics.pstdev(times):.2f} ms")

print(f"Frequencia teorica: {1000 / mean_time:.2f} Hz")

print(f"Media de cones: {statistics.mean(cones):.2f}")
print(f"Minimo de cones: {min(cones)}")
print(f"Maximo de cones: {max(cones)}")

print("\nResultados salvos em benchmark.csv")
