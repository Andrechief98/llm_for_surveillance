
import re
from pathlib import Path

# ==================================================
# 1. INPUT FILES
# ==================================================

SCRIPT_DIR = Path(__file__).resolve().parent

INPUT_FILES = {
    ("deterministic", "success_rate"):
        SCRIPT_DIR / "success_rate_overview_deterministic.tex",

    ("deterministic", "eta"):
        SCRIPT_DIR / "inspection_efficiency_overview_deterministic.tex",

    ("uncertain", "success_rate"):
        SCRIPT_DIR / "success_rate_overview_uncertain.tex",

    ("uncertain", "eta"):
        SCRIPT_DIR / "inspection_efficiency_overview_uncertain.tex",

    ("deterministic", "hir"):
        SCRIPT_DIR / "human_intervention_rate_overview_deterministic.tex",

    ("uncertain", "hir"):
        SCRIPT_DIR / "human_intervention_rate_overview_uncertain.tex",
}

OUTPUT_FILE = SCRIPT_DIR / "final_table_metrics.tex"


# ==================================================
# 2. CONFIGURATION
# ==================================================

SCENARIOS = ["deterministic", "uncertain"]

METRICS = ["success_rate", "eta", "hir"]

NS_VALUES = [1, 2, 3, 4]

SOURCE_METHODS = [
    "HITL", "AUTO", "ILP-B30", "ILP-B60", "ILP-B120"
]

METHOD_MAP = {
    "HITL": "HITL",
    "AUTO": "LLM",
    "ILP-B30": "ILP-30",
    "ILP-B60": "ILP-60",
    "ILP-B120": "ILP-120",
}

METHODS = ["LLM", "HITL", "ILP-30", "ILP-60", "ILP-120"]


# ==================================================
# 3. VALUE FORMATTING
# ==================================================

def format_value(value):
    """
    Round mean and standard deviation to 2 decimal places.
    """

    match = re.search(
        r"([-+]?\d*\.?\d+)\s*±\s*([-+]?\d*\.?\d+)",
        value
    )

    if match:
        mean = float(match.group(1))
        std = float(match.group(2))

        return f"{mean:.2f} ± {std:.2f}"

    return value


# ==================================================
# 4. PARSE SR AND ETA TABLES
# ==================================================

def extract_tabular(filename):

    path = Path(filename)

    if not path.exists():
        raise FileNotFoundError(
            f"File not found: {path.resolve()}"
        )

    content = path.read_text(encoding="utf-8")

    match = re.search(
        r"\\begin\{tabular\}.*?\}(.*?)\\end\{tabular\}",
        content,
        re.DOTALL
    )

    if not match:
        raise ValueError(
            f"No tabular environment found in {filename}"
        )

    return match.group(1)


def parse_latex_file(filename):

    body = extract_tabular(filename)

    rows = re.split(r"\\\\", body)

    results = {}

    for row in rows:

        row = re.sub(
            r"\\(toprule|midrule|bottomrule|hline)\b",
            "",
            row
        )

        row = row.strip()

        if "&" not in row:
            continue

        cells = [cell.strip() for cell in row.split("&")]

        ns_match = re.match(r"^\s*(\d+)\s*$", cells[0])

        if not ns_match:
            continue

        ns = int(ns_match.group(1))

        if len(cells) < 6:
            raise ValueError(
                f"Invalid number of columns in {filename}, Ns={ns}"
            )

        values = {}

        for source_method, value in zip(
            SOURCE_METHODS, cells[1:6]
        ):

            value = value.split("%")[0].strip()
            value = format_value(value)

            values[METHOD_MAP[source_method]] = value

        results[ns] = values

    if not results:
        raise ValueError(
            f"No data rows extracted from {filename}"
        )

    return results


# ==================================================
# 5. PARSE HIR TABLES
# ==================================================

def parse_hir_file(filename):

    body = extract_tabular(filename)

    rows = re.split(r"\\\\", body)

    results = {}

    for row in rows:

        row = re.sub(
            r"\\(toprule|midrule|bottomrule|hline)\b",
            "",
            row
        )

        row = row.strip()

        if "&" not in row:
            continue

        cells = [cell.strip() for cell in row.split("&")]

        # First column: Ns
        ns_match = re.match(r"^\s*(\d+)\s*$", cells[0])

        if not ns_match:
            continue

        ns = int(ns_match.group(1))

        if len(cells) < 2:
            raise ValueError(
                f"Invalid HIR table in {filename}, Ns={ns}"
            )

        # Second column: Mean ± Standard Deviation
        value = cells[1].split("%")[0].strip()

        results[ns] = format_value(value)

    if not results:
        raise ValueError(
            f"No HIR data extracted from {filename}"
        )

    return results


# ==================================================
# 6. LOAD ALL TABLES
# ==================================================

data = {}
hir_data = {}

print("\nREADING SOURCE FILES")
print("=" * 60)

for key, filename in INPUT_FILES.items():

    scenario, metric = key

    print(f"Reading: {filename}")

    if metric == "hir":

        parsed = parse_hir_file(filename)
        hir_data[scenario] = parsed

    else:

        parsed = parse_latex_file(filename)
        data[key] = parsed

    print(f"  Extracted Ns: {list(parsed.keys())}")


# ==================================================
# 7. RETRIEVE VALUES
# ==================================================

def get_value(scenario, metric, ns, method):

    if metric == "hir":

        # HIR is available only for HITL
        if method == "HITL":
            return hir_data.get(scenario, {}).get(ns, "")

        return "-"

    key = (scenario, metric)

    return data.get(key, {}).get(ns, {}).get(method, "")


# ==================================================
# 8. EXTRACT MEAN
# ==================================================

def extract_mean(value):

    if not value or value == "-":
        return None

    value = re.sub(r"\\cellcolor\{[^}]*\}", "", value)
    value = re.sub(r"\\textbf\{(.*?)\}", r"\1", value)

    match = re.search(
        r"([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)",
        value
    )

    if match:
        return float(match.group(1))

    return None


# ==================================================
# 9. IDENTIFY BEST METHOD
# ==================================================

def get_best_method(scenario, metric, ns):

    # HIR is excluded from method comparison
    if metric == "hir":
        return set()

    values = {}

    for method in METHODS:

        value = get_value(
            scenario, metric, ns, method
        )

        mean = extract_mean(value)

        if mean is not None:
            values[method] = mean

    if not values:
        return set()

    best_value = max(values.values())

    best_methods = {
        method
        for method, value in values.items()
        if value == best_value
    }

    # Highlight HITL only if it shares the maximum
    if "HITL" in best_methods:
        return {"HITL"}

    return set()


# ==================================================
# 10. GENERATE FINAL TABLE
# ==================================================

def generate_table():

    lines = []

    lines.append(r"\setlength{\tabcolsep}{2.4pt}")
    lines.append(r"\begin{table*}[t]")
    lines.append(r"\centering")
    lines.append(r"\scriptsize")

    # 2 identification columns + 6 metric columns
    lines.append(
        r"\begin{tabular}{cl|ccc|ccc}"
    )

    lines.append(r"\toprule")

    # First header row
    lines.append(
        r"\multirow{3}{*}{\textbf{$\boldsymbol{N_s}$}}"
        r" & \multirow{3}{*}{\textbf{Method}}"
        r" & \multicolumn{6}{c}{\textbf{Experiments}} \\"
    )

    lines.append(
        r"\cmidrule(lr){3-8}"
    )

    # Second header row
    lines.append(
        r" & & \multicolumn{3}{c|}{\textbf{Deterministic}}"
        r" & \multicolumn{3}{c}{\textbf{Uncertain}} \\"
    )

    lines.append(
        r"\cmidrule(lr){3-5} \cmidrule(lr){6-8}"
    )

    # Third header row
    metric_headers = [
        r"$\mathbf{\overline{SR}\uparrow}$",
        r"$\boldsymbol{\overline{\eta}\uparrow}$",
        r"$\mathbf{\overline{HIR}\downarrow}$"
    ]

    lines.append(
        " & & " + " & ".join(metric_headers * 2) + r" \\"
    )

    lines.append(r"\midrule")

    # Generate data rows
    for ns in NS_VALUES:

        for method in METHODS:

            row = []

            # Ns column
            if method == METHODS[0]:
                row.append(rf"\multirow{{5}}{{*}}{{{ns}}}")
            else:
                row.append("")

            # Method column
            if method == "HITL":
                row.append(r"\cellcolor{green!20}HITL")
            else:
                row.append(method)

            # Six metric values
            for scenario in SCENARIOS:

                for metric in METRICS:

                    value = get_value(
                        scenario,
                        metric,
                        ns,
                        method
                    )

                    # Identify best method
                    best_methods = get_best_method(
                        scenario,
                        metric,
                        ns
                    )

                    # Highlight HITL background
                    if method == "HITL":
                        value = (
                            rf"\cellcolor{{green!20}}{value}"
                        )

                    # Bold the highest mean value
                    if method in best_methods:
                        value = rf"\textbf{{{value}}}"

                    row.append(value)

            lines.append(" & ".join(row) + r" \\")

        if ns != NS_VALUES[-1]:
            lines.append(r"\hline")

    lines.append(r"\bottomrule")
    lines.append(r"\end{tabular}")

    lines.append(
        r"\caption{Performance metrics for deterministic "
        r"and uncertain scenarios.}"
    )

    lines.append(r"\label{tab:metrics}")
    lines.append(r"\end{table*}")

    return "\n".join(lines)


# ==================================================
# 11. SAVE AND PRINT
# ==================================================

latex_table = generate_table()

Path(OUTPUT_FILE).write_text(
    latex_table,
    encoding="utf-8"
)

print("\n" + "=" * 60)
print("FINAL LATEX TABLE")
print("=" * 60)

print(latex_table)

print(f"\nTable saved to: {OUTPUT_FILE}")
