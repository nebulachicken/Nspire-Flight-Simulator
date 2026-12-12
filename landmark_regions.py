"""Global scenery grid centers for the 31-city landmark pack."""

from dataclasses import dataclass
import math

EARTH_RADIUS = 6371000
METERS_PER_PIXEL = 80
CITY_IMAGE_SIZE = 512


@dataclass(frozen=True)
class Region:
    slug: str
    name: str
    country: str
    latitude: float
    longitude: float
    size: int = CITY_IMAGE_SIZE
    # Optional additional downtown centers used to balance building selection.
    centers: tuple = ()

    @property
    def bounds(self):
        half_lat = math.degrees(self.size * METERS_PER_PIXEL / (2 * EARTH_RADIUS))
        half_lon = half_lat / math.cos(math.radians(self.latitude))
        return (self.longitude - half_lon, self.latitude - half_lat,
                self.longitude + half_lon, self.latitude + half_lat)

    @property
    def downtown(self):
        return self.centers or ((self.latitude, self.longitude),)


# The supplied city list contains 31 names, despite the request's "30 cities" label.
# Keep every explicitly listed location rather than silently dropping one.
REGIONS = (
    # Europe
    Region("paris", "Paris", "FRA", 48.8566, 2.3522),
    Region("london", "London", "GBR", 51.5074, -0.1278),
    Region("rome", "Rome", "ITA", 41.9028, 12.4964),
    Region("istanbul", "Istanbul", "TUR", 41.0082, 28.9784),
    Region("barcelona", "Barcelona", "ESP", 41.3874, 2.1686),
    Region("amsterdam", "Amsterdam", "NLD", 52.3676, 4.9041),
    Region("prague", "Prague", "CZE", 50.0755, 14.4378),
    Region("vienna", "Vienna", "AUT", 48.2082, 16.3738),
    Region("athens", "Athens", "GRC", 37.9838, 23.7275),
    Region("venice", "Venice", "ITA", 45.4408, 12.3155),
    Region("berlin", "Berlin", "DEU", 52.5200, 13.4050),

    # North America
    Region("new-york-city", "New York City", "USA", 40.7128, -74.0060,
           centers=((40.7525, -73.9822), (40.7130, -74.0095))),
    Region("san-francisco", "San Francisco", "USA", 37.7749, -122.4194),
    Region("chicago", "Chicago", "USA", 41.8781, -87.6298),
    Region("los-angeles", "Los Angeles", "USA", 34.0522, -118.2437),
    Region("mexico-city", "Mexico City", "MEX", 19.4326, -99.1332),
    Region("toronto", "Toronto", "CAN", 43.6532, -79.3832),

    # Asia and the Middle East
    Region("tokyo", "Tokyo", "JPN", 35.6762, 139.6503),
    Region("kyoto", "Kyoto", "JPN", 35.0116, 135.7681),
    Region("hong-kong", "Hong Kong", "HKG", 22.3193, 114.1694),
    Region("singapore", "Singapore", "SGP", 1.3521, 103.8198),
    Region("seoul", "Seoul", "KOR", 37.5665, 126.9780),
    Region("bangkok", "Bangkok", "THA", 13.7563, 100.5018),
    Region("mumbai", "Mumbai", "IND", 19.0760, 72.8777),
    Region("dubai", "Dubai", "ARE", 25.2048, 55.2708),
    Region("jerusalem", "Jerusalem", "ISR", 31.7683, 35.2137),

    # South America
    Region("rio-de-janeiro", "Rio de Janeiro", "BRA", -22.9068, -43.1729),
    Region("buenos-aires", "Buenos Aires", "ARG", -34.6037, -58.3816),

    # Africa
    Region("cairo", "Cairo", "EGY", 30.0444, 31.2357),
    Region("cape-town", "Cape Town", "ZAF", -33.9249, 18.4241),

    # Oceania
    Region("sydney", "Sydney", "AUS", -33.8688, 151.2093),
)

if len(REGIONS) != 31:
    raise RuntimeError(f"Expected all 31 explicitly listed cities, found {len(REGIONS)}")
if any(region.size != CITY_IMAGE_SIZE for region in REGIONS):
    raise RuntimeError("All city grids must use the same 80 m/px output scale")
