import matplotlib.pyplot as plt

def load_splines(path):
    splines = []
    with open(path, "r") as file:
        x, y = [], []
        for line in file:
            if line.strip() == "":
                if x:
                    splines.append((x, y))
                    x, y = [], []
            else:
                px, py = map(float, line.strip().split(","))
                x.append(px)
                y.append(py)
        if x:
            splines.append((x, y))
    return splines

splines = load_splines("spline_lattice_data.csv")

plt.figure(figsize=(12, 8), dpi=150)

for x, y in splines:
    plt.plot(x, y)

plt.gca().set_aspect("equal", adjustable="box")
plt.grid(True)
plt.title("Spline Lattice")
plt.xlabel("X")
plt.ylabel("Y")
plt.show()