
def routh_table(coefficients):
    """
    Build the Routh-Hurwitz table.
    coefficients: polynomial coefficients, highest power first.
    """

    n = len(coefficients)
    columns = (n + 1) // 2

    table = [[0.0] * columns for _ in range(n)]

    # Fill the first two rows
    table[0] = coefficients[0::2] + [0.0] * columns
    table[1] = coefficients[1::2] + [0.0] * columns

    table[0] = table[0][:columns]
    table[1] = table[1][:columns]

    # Calculate the remaining rows
    for i in range(2, n):
        for j in range(columns - 1):
            epsilon = 1e-6

            if abs(table[i - 1][0]) < epsilon:
               table[i - 1][0] = epsilon

            table[i][j] = (
                table[i - 1][0] * table[i - 2][j + 1]
                - table[i - 2][0] * table[i - 1][j + 1]
            ) / table[i - 1][0]

    return table


# Test polynomial
coefficients = [1, 2, 1, 2]

table = routh_table(coefficients)

print("Routh-Hurwitz Table:")
for row in table:
    print(row)

# Count sign changes in the first column
first_column = [row[0] for row in table]
sign_changes = sum(
    first_column[i] * first_column[i - 1] < 0
    for i in range(1, len(first_column))
)

print("\nFirst column:", first_column)
print("Sign changes:", sign_changes)

if sign_changes == 0:
    print("System is STABLE")
else:
    print("System is UNSTABLE")
    print("Number of RHP poles:", sign_changes)
