import re
import matplotlib.pyplot as plt

# file_path = "0.1HZ.txt"
file_path = "/home/erl/NSK/motor_control/data.txt"

expected = []
current = []
error = []
gain = []

# Regex pattern to capture numbers
pattern = re.compile(
    r"Expected Angle\s*::\s*([\d\.\-]+)\s*\|\|Current Angle\s*::\s*([\d\.\-]+)\s*\|\|Error\s*::\s*([\d\.\-]+)\s*\|\|Gain\s*::\s*([\d\.\-]*)"
)

with open(file_path, "r") as f:
    for line in f:
        match = pattern.search(line)
        if match:
            expected.append(float(match.group(1)))
            current.append(float(match.group(2)))
            error.append(float(match.group(3)))
            if match.group(4) != "":
                gain.append(float(match.group(4)))
            else:
                gain.append(float("nan"))  # placeholder if missing

print("Maximum error ::",max(error))
print("Minimum error ::",min(error))

# Create subplots (3 rows, 1 column)
#fig, axs = plt.subplots(2, 1, figsize=(12, 20), sharex=True)
fig, axs = plt.subplots(3, 1, figsize=(12, 8), sharex=True)

# Row 1: Expected vs Current
axs[0].plot(expected, label="Expected Angle")
axs[0].plot(current, label="Current Angle")
axs[0].set_ylabel("Angle (deg)")
axs[0].set_title("Expected vs Current Angle")
axs[0].legend()
axs[0].grid(True)

# Row 2: Error
axs[1].plot(error, label="Error", color="red")
axs[1].set_ylabel("Error")
axs[1].set_title("Error over Samples")
axs[1].legend()
axs[1].grid(True)

# Row 3: Gain
axs[2].plot(gain, label="Gain", color="green")
axs[2].set_xlabel("Sample Index")
axs[2].set_ylabel("Gain")
axs[2].set_title("Gain over Samples")
axs[2].legend()
axs[2].grid(True)

plt.tight_layout()
plt.show()

