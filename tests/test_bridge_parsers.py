"""Host regression checks for the bridge's input classifier."""
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
TEST = r'''
#include <assert.h>
#include <limits.h>
#include "input_classifier.h"

int main(void) {
    input_classifier_reset();
    input_classifier_record_move(INT16_MIN, 0);
    assert(ic_total_magnitude == 32768);
    input_classifier_record_move(INT16_MIN, INT16_MIN);
    assert(ic_total_magnitude == 98304);
    return 0;
}
'''
with tempfile.TemporaryDirectory() as temp:
    temp = Path(temp)
    (temp / 'test.c').write_text(TEST)
    subprocess.run(['cc', '-std=c11', '-fsanitize=address,undefined', f'-I{ROOT / "bridge"}',
                    str(temp / 'test.c'), '-o', str(temp / 'test')], check=True)
    subprocess.run([str(temp / 'test')], check=True)
    print('bridge input classifier: passed')
