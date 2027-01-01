"""What a far station reads: nought to nine and its last word in ten tongues, by their sounds.

    TONGUES['finnish'].digits[1]      # 'y k s i': each sound one of `spoken.SOUNDS`, a colon after a long one
"""
from typing import NamedTuple


class Tongue(NamedTuple):

    """A tongue: its words for nought to nine, its word for the end; how fast it goes; how far its pitch swings; each digit's tone."""

    digits: tuple
    ends: str
    pace: float
    swing: float
    tones: tuple = ()


#: How a syllable's pitch goes, shares of the voice's own at its beginning, its middle and its end.
TONES = {'level': (1.28, 1.28, 1.25), 'rises': (0.92, 1.0, 1.28), 'dips': (0.95, 0.78, 1.02), 'falls': (1.38, 1.12, 0.80)}

TONGUES = {
    'swedish': Tongue(('n O l', 'E t', 't v o:', 't r e:', 'f y: r a', 'f E m', 's E k s', 'S }:', 'O t a', 'n i: u'), 'k l A: r t s l }: t', 1.0, 0.22),
    'finnish': Tongue(('n o l l a', 'y k s i', 'k a k s i', 'k o l m e', 'n e l j {', 'v i: s i', 'k u: s i', 's E i t s E m { n', 'k a h d E k s a n', 'y h d E k s { n'),
                      'l o p p u', 1.12, 0.10),
    'english': Tongue(('z I r o', 'w V n', 't u:', 't r i:', 'f O w @', 'f a I f', 's I k s', 's E v E n', 'e I t', 'n a I n @'), 'r O d Z @ o v @', 1.0, 0.18),
    'german': Tongue(('n U l', 'a I n s', 'ts v o:', 'd R a I', 'f i: @', 'f Y n f', 'z E k s', 'z i: b @ n', 'a x t', 'n O Y n'), 'E n d @', 0.95, 0.14),
    'russian': Tongue(('n o l', 'a d i n', 'd v a', 't r i', 'tS E t 1 r E', 'p j a t', 'S E s t', 's j E m', 'v o s E m', 'd j E v j a t'), 'p r i j o m', 1.05, 0.20),
    'spanish': Tongue(('s E r o', 'u n o', 'd o s', 't r E s', 'k w a t r o', 's i n k o', 's E i s', 's j E t E', 'o tS o', 'n w E v E'), 'k a m b j o', 1.18, 0.16),
    'french': Tongue(('z e r o', '9 N', 'd 2', 't R w a', 'k a t R', 's E N k', 's i s', 's E t', 'y i t', 'n 9 f'), 't E r m i n e', 1.08, 0.12),
    'japanese': Tongue(('z e r o', 'i tS i', 'n i', 's a n', 'j o n', 'g o', 'r o k u', 'n a n a', 'h a tS i', 'k j u:'), 'd o: z o', 1.15, 0.15),
    'mandarin': Tongue(('l i N', 'i:', 'a r', 's a n', 's 1', 'w u', 'l j o u', 'tS i', 'p a', 'tS j o u'), 'w a n p i', 1.0, 0.0,
                       ('rises', 'level', 'falls', 'level', 'falls', 'dips', 'falls', 'level', 'level', 'dips')),
    'arabic': Tongue(('s i f r', 'w a: h i d', 'i T n a: n', 'T a l a: T a', 'a r b a a', 'x a m s a', 's i t a', 's a b a', 'T a m a: n j a', 't i s a'), 'i n t a h a:', 1.05, 0.20),
}
