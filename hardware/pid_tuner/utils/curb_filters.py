"""
Filters for LUCI curb-height readings (Curb Climb tab).

Each filter turns the raw max-height samples from
line_fits_stream.collect_max_heights() into one height; the samples
themselves are not changed or selected.  Qt-free.
"""

import statistics
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

SAMPLE_COUNT_OPTIONS = tuple(range(10, 50, 5))  # 10, 15, ... 45
DEFAULT_SAMPLE_COUNT = 10
MAX_SPREAD_OPTIONS_IN = (None, 0.25, 0.5, 1.0)  # None = no spread check
DEFAULT_MAX_SPREAD_IN = 0.5
DEFAULT_OFFSET_IN = 1.75  # same as line_fits_stream.CURB_HEIGHT_OFFSET_IN

# Collecting n samples may take up to this long; 20 samples get the 6 s the
# driver uses
TIMEOUT_S_PER_SAMPLE = 0.3
MIN_TIMEOUT_S = 3.0

TRIM_FRACTION = 0.2  # trimmed mean: drop this fraction from each end
OUTLIER_MADS = 3.0  # average without outliers: band in scaled MADs
MAD_TO_SIGMA = 1.4826
OUTLIER_MIN_BAND_IN = 0.25  # band when the MAD is 0


def _average(samples: List[float]) -> Tuple[float, List[float]]:
    return statistics.mean(samples), samples


def _median(samples: List[float]) -> Tuple[float, List[float]]:
    return statistics.median(samples), samples


def _trimmed_mean(samples: List[float]) -> Tuple[float, List[float]]:
    ordered = sorted(samples)
    k = int(len(ordered) * TRIM_FRACTION)
    used = ordered[k : len(ordered) - k]
    return statistics.mean(used), used


def _average_without_outliers(samples: List[float]) -> Tuple[float, List[float]]:
    median = statistics.median(samples)
    mad = statistics.median(abs(s - median) for s in samples)
    band = OUTLIER_MADS * MAD_TO_SIGMA * mad if mad > 0 else OUTLIER_MIN_BAND_IN
    used = [s for s in samples if abs(s - median) <= band]
    return statistics.mean(used), used


def _percentile_75(samples: List[float]) -> Tuple[float, List[float]]:
    return statistics.quantiles(samples, n=4, method="inclusive")[2], samples


# name -> filter(samples) -> (height, samples the height is based on)
FILTERS: Dict[str, Callable[[List[float]], Tuple[float, List[float]]]] = {
    "Average": _average,
    "Median": _median,
    f"Trimmed mean ({TRIM_FRACTION:.0%})": _trimmed_mean,
    "Average without outliers": _average_without_outliers,
    "75th percentile": _percentile_75,
}
DEFAULT_FILTER = "Average"


@dataclass(frozen=True)
class CurbFilterSettings:
    num_samples: int = DEFAULT_SAMPLE_COUNT
    method: str = DEFAULT_FILTER
    max_spread_in: Optional[float] = DEFAULT_MAX_SPREAD_IN
    offset_in: float = DEFAULT_OFFSET_IN

    @property
    def timeout_s(self) -> float:
        return max(MIN_TIMEOUT_S, TIMEOUT_S_PER_SAMPLE * self.num_samples)


@dataclass(frozen=True)
class CurbMeasurement:
    settings: CurbFilterSettings
    samples: List[float] = field(repr=False)
    used: List[float] = field(repr=False)
    filtered_in: float  # filter result, before the offset
    spread_in: float  # max - min of the samples the filter used
    std_in: float  # standard deviation of those samples

    @property
    def height_in(self) -> float:
        """Filtered minus the offset: the height the curb pose is solved for."""
        return self.filtered_in - self.settings.offset_in

    @property
    def spread_ok(self) -> bool:
        limit = self.settings.max_spread_in
        return limit is None or self.spread_in <= limit

    def summary(self) -> str:
        return (
            f"{self.height_in:.2f} in (filtered {self.filtered_in:.2f} in, "
            f"{self.settings.method.lower()} of {len(self.samples)}, "
            f"spread {self.spread_in:.2f} in)"
        )


def measure(samples: List[float], settings: CurbFilterSettings) -> CurbMeasurement:
    filtered, used = FILTERS[settings.method](list(samples))
    return CurbMeasurement(
        settings=settings,
        samples=list(samples),
        used=list(used),
        filtered_in=filtered,
        spread_in=max(used) - min(used),
        std_in=statistics.pstdev(used),
    )
