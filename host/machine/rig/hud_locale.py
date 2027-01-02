"""Locale-aware retrofuturist HUD lettering for Asian locales, defaulting to Japanese katakana.

Detects the machine's active locale (`COAXIAL_LOCALE`, POSIX `LC_ALL`/`LANG`, Win32
`GetUserDefaultLocaleName`, or `locale.getlocale`) and selects the matching Asian country's
native script across East, Southeast, South, Central, and West Asia. Non-Asian locales keep
the classic Blade Runner halfwidth katakana default. Provides grapheme-cluster and East Asian
wide-character width helpers so wide and combining scripts never shear fixed terminal columns.
"""
import ctypes
import functools
import locale
import os
import re
import unicodedata

#: What `clusters` tells of a character twice as broad as the rest.
WIDE_CELLS = 2

try:
    from rich.cells import get_character_cell_size as _rich_char_width
except ImportError:
    _rich_char_width = None

#: The variable that names the lettering's locale over the machine's own.
ENV = 'COAXIAL_LOCALE'
#: Win32's LOCALE_NAME_MAX_LENGTH, a locale name's characters at most, its end's zero too.
LOCALE_NAME_MAX = 85

#: Fast C-level match for strings where every codepoint is guaranteed to occupy exactly one terminal cell.
_SINGLE_CELL = re.compile(r'^[\x20-\x7e\u2500-\u259f\u2800-\u28ff\uff61-\uff9f]*$').match

#: Classic Blade Runner halfwidth katakana pages (exact default on ja and non-Asian locales).
_JA_PAGES = {
    'COAXIAL 63100': ('ｺｱｷｼｬﾙ', '>> ｼｽﾃﾑ ﾀｲｷ', 'ｼｭﾀｰﾐﾅﾙ 01'),
    'SESSION': ('ｾｯｼｮﾝ', '>> ｼｽﾃﾑ ｶﾝｼ', 'ﾘｸﾞ ｲﾁﾗﾝ 6'),
    'BOARD ATTITUDE': ('ｷﾊﾞﾝ ｼｾｲ', '>> ﾁｬｸﾘｸﾁ ﾀﾝｻｸﾁｭｳ', 'ﾁﾊﾞ ｽﾌﾟﾗｳﾙ ﾅﾋﾞ 7G'),
    'SHAFT ANGLE': ('ｼﾞｸ ｶｸﾄﾞ', '>> ｶｸﾄﾞ ﾂｲｾｷ', 'A1335 ｼﾞｷ ｾﾝｻ'),
    'METER BRIDGE': ('ｹｲｷ ﾌﾞﾘｯｼﾞ', '>> ｹｲｿｸﾁｭｳ', 'ﾁｬﾝﾈﾙ 10 ｶﾝｼ'),
    'CAPTURE': ('ｷｬﾌﾟﾁｬ', '>> ｼｭｳﾛｸﾁｭｳ', 'ﾘﾝｸﾞ ﾊﾞｯﾌｧ 2'),
    'GATE DRIVERS': ('ｹﾞｰﾄ ﾄﾞﾗｲﾊﾞ', '>> ｹﾞｰﾄ ｸﾄﾞｳ', 'TIM1 50kHz ﾁｭｳｼﾝ'),
    'ROTOR OBSERVER': ('ﾛｰﾀ ｶﾝｿｸ', '>> ﾛｰﾀ ﾂｲｾｷ', 'ﾄﾞﾗｲﾌﾞ 10 ｽｲﾃｲ'),
    'THERMAL OBSERVER': ('ﾈﾂ ｶﾝｿｸ', '>> ﾈﾂ ｽｲﾃｲﾁｭｳ', 'ｵﾌﾞｻﾞｰﾊﾞ 8 ｺﾞｼﾞｹﾞﾝ'),
    'MOTOR CONTROLLER': ('ﾓｰﾀ ｾｲｷﾞｮ', '>> ｸﾄﾞｳ ｼﾞｭﾝﾋﾞ', 'ﾄﾞﾗｲﾌﾞ 10'),
    'BOARD CHAT': ('ﾂｳｼﾝ', '>> ﾂｳｼﾝﾁｭｳ', 'ﾛｰｶﾙ ﾓﾃﾞﾙ ｾﾂｿﾞｸ'),
    'RENDER': ('ｴﾝｼﾞﾝ', '>> ｴﾝｼﾞﾝ ｼｹﾝ', 'ｷｭｰﾌﾞ ﾃｽﾄﾍﾞｯﾄﾞ'),
    'HUMANOID': ('ﾋｭｰﾏﾉｲﾄﾞ', '>> ﾎｺｳﾁｭｳ', 'ｼﾞｭｳﾘｮｸ 9.81'),
    'HELIQUAD 3D FLYING': ('ﾍﾘｸｱｯﾄﾞ 3D', '>> ﾋｺｳﾁｭｳ', 'ﾛｰﾀ 4 3D'),
    'QUAD ACRO FLYING': ('ｸｱｯﾄﾞ ｱｸﾛ', '>> ﾋｺｳﾁｭｳ', 'ﾛｰﾀ 4 ｾﾞﾝｶｲ'),
    'HELICOPTER 3D FLYING': ('ﾍﾘｺﾌﾟﾀ 3D', '>> ﾋｺｳﾁｭｳ', 'ﾛｰﾀ 2 3D'),
    'ORNITHOPTER DUNE FLYING': ('ｵｰﾆｿﾌﾟﾀ', '>> ﾊﾊﾞﾀｷ ﾋｺｳ', 'ﾖｸ 4 ｻﾊﾞｸ'),
    'AIRCRAFT XE AEROBATICS': ('ｴｱﾛﾊﾞﾃｨｸｽ', '>> ｷｮｸｷﾞ ﾋｺｳ', '3D ﾄﾙｸﾛｰﾙ'),
    'SYSTEM ATLAS': ('ｼｽﾃﾑ ｱﾄﾗｽ', '>> ﾁｽﾞ ﾃﾝｶｲ', 'ﾀｰﾐﾅﾙ ｶﾗ ｼｬﾝﾄ'),
    'QUIT': ('ｼｭｳﾘｮｳ', '>> ｼｭｳﾘｮｳ', 'ﾀｰﾐﾅﾙ ﾍｲｻ'),
}

_JA_PACK = {
    'lang': 'ja',
    'pages': _JA_PAGES,
    'locked': 'ﾛｯｸ ｵﾝ',
    'sub_names': ('ｼﾞｶｲ', 'ｵﾝﾄﾞ'),
    'pitch': 'ﾋﾟｯﾁ',
    'bank': 'ﾊﾞﾝｸ',
    'gate': 'ｹﾞｰﾄ',
    'marked': 'ｼｷﾍﾞﾂ',
}

#: Compact 26-term lexicon per Asian language pack (LTR terminal-safe).
#: Order: (coaxial, session, attitude, angle, meter, capture, gate_drv, rotor, thermal,
#:         motor, chat, render, humanoid, quad, heli, orni, aero, atlas, quit,
#:         locked, standby, track, flight, field, temp, marked)
LEXICONS = {
    'ko': (
        '코액셜', '세션', '기판 자세', '축 각도', '계기 브리지', '캡처',
        '게이트', '로터 관측', '열 관측', '모터 제어', '통신', '엔진',
        '휴머노이드', '쿼드 아크로', '헬리 3D', '오르니톱터', '곡예 비행', '시스템 지도',
        '종료', '잠금 온', '대기', '추적중', '비행중', '자계', '온도', '식별',
    ),
    'zh_hans': (
        '同轴', '会话', '板姿态', '轴角度', '仪表桥', '采集',
        '栅极驱动', '转子观测', '热观测', '电机控制', '通信', '渲染',
        '人形机', '四旋翼', '直升机 3D', '扑翼机', '特技飞行', '系统图谱',
        '退出', '锁定', '待机', '追踪中', '飞行中', '磁场', '温度', '识别',
    ),
    'zh_hant': (
        '同軸', '會話', '板姿態', '軸角度', '儀表橋', '採集',
        '柵極驅動', '轉子觀測', '熱觀測', '電機控制', '通信', '渲染',
        '人形機', '四旋翼', '直升機 3D', '撲翼機', '特技飛行', '系統圖譜',
        '退出', '鎖定', '待機', '追蹤中', '飛行中', '磁場', '溫度', '識別',
    ),
    'th': (
        'โคแอกเชียล', 'เซสชัน', 'ท่าบอร์ด', 'มุมเพลา', 'มิเตอร์', 'บันทึก',
        'เกตไดรเวอร์', 'โรเตอร์', 'ความร้อน', 'มอเตอร์', 'สื่อสาร', 'เรนเดอร์',
        'หุ่นยนต์', 'ควอด', 'เฮลิ 3D', 'ปีกกระพือ', 'ผาดโผน', 'แผนผัง',
        'ออก', 'ล็อก ออน', 'พร้อม', 'ติดตาม', 'กำลังบิน', 'สนาม', 'อุณหภูมิ', 'ระบุ',
    ),
    'vi': (
        'ĐỒNG TRỤC', 'PHIÊN', 'TƯ THẾ', 'GÓC TRỤC', 'CẦU ĐO', 'GHI MẪU',
        'KÍCH CỔNG', 'QUAN SÁT', 'NHIỆT ĐỘ', 'ĐIỀU KHIỂN', 'LIÊN LẠC', 'KẾT XUẤT',
        'NGƯỜI MÁY', 'QUAD ACRO', 'TRỰC THĂNG', 'CÁNH VỖ', 'NHÀO LỘN', 'BẢN ĐỒ',
        'THOÁT', 'KHÓA BẬT', 'CHỜ', 'THEO DÕI', 'ĐANG BAY', 'TỪ TRƯỜNG', 'NHIỆT', 'NHẬN DIỆN',
    ),
    'hi': (
        'कोएक्सियल', 'सत्र', 'बोर्ड स्थिति', 'कोण', 'मीटर', 'रिकॉर्ड',
        'गेट ड्राइव', 'रोटर', 'तापमान', 'मोटर', 'संचार', 'रेंडर',
        'ह्यूमनॉयड', 'क्वाड', 'हेली 3D', 'ओर्निथोप्टर', 'एयरोबैटिक', 'एटलस',
        'बंद', 'लॉक ऑन', 'तैयार', 'ट्रैक', 'उड़ान', 'क्षेत्र', 'ताप', 'चिह्नित',
    ),
    'bn': (
        'কোএক্সিয়াল', 'সেশন', 'অবস্থান', 'কোণ', 'মিটার', 'ধারণ',
        'গেট ড্রাইভ', 'রোটর', 'তাপ', 'মোটর', 'সংযোগ', 'রেন্ডার',
        'রোবট', 'কোয়াড', 'হেলি 3D', 'ডানাযান', 'এয়ারো', 'মানচিত্র',
        'বন্ধ', 'লক অন', 'প্রস্তুত', 'ট্র্যাক', 'উড়্ডয়ন', 'ক্ষেত্র', 'তাপ', 'চিহ্নিত',
    ),
    'ta': (
        'கோஆக்சியல்', 'அமர்வு', 'நிலை', 'கோணம்', 'அளவி', 'பதிவு',
        'கேட் இயக்கி', 'சுழலி', 'வெப்பம்', 'மோட்டார்', 'தொடர்பு', 'காட்சி',
        'ரோபோ', 'குவாட்', 'ஹெலி 3D', 'இறகு', 'வான்கலை', 'வரைபடம்',
        'வெளியேறு', 'பூட்டு', 'தயார்', 'தொடர்', 'பறப்பு', 'புலம்', 'வெப்ப', 'குறி',
    ),
    'ne': (
        'कोएक्सियल', 'सत्र', 'स्थिति', 'कोण', 'मिटर', 'रेकर्ड',
        'गेट ड्राइभ', 'रोटर', 'ताप', 'मोटर', 'सम्पर्क', 'रेन्डर',
        'रोबट', 'क्वाड', 'हेली 3D', 'पखेटा', 'एयरो', 'नक्सा',
        'बन्द', 'लक अन', 'तयार', 'ट्र्याक', 'उडान', 'क्षेत्र', 'ताप', 'चिन्ह',
    ),
    'id': (
        'KOAKSIAL', 'SESI', 'SIKAP', 'SUDUT', 'METER', 'REKAM',
        'GERBANG', 'ROTOR', 'TERMAL', 'MOTOR', 'TALIA', 'RENDER',
        'HUMANOID', 'KUAD', 'HELI 3D', 'ORNITOPTER', 'AKROBATIK', 'ATLAS',
        'KELUAR', 'TERKUNCI', 'SIAGA', 'LACAK', 'TERBANG', 'MEDAN', 'SUHU', 'TANDA',
    ),
    'ms': (
        'KOAKSIAL', 'SESI', 'SIKAP', 'SUDUT', 'METER', 'RAKAM',
        'PEMACU', 'ROTOR', 'TERMA', 'MOTOR', 'PAUTAN', 'RENDER',
        'HUMANOID', 'KUAD', 'HELI 3D', 'ORNITOPTER', 'AKROBATIK', 'ATLAS',
        'TAMAT', 'TERKUNCI', 'SEDIA', 'JEJAK', 'TERBANG', 'MEDAN', 'SUHU', 'TANDA',
    ),
    'tl': (
        'KOAKSIYAL', 'SESYON', 'POSISYON', 'ANGGULO', 'METRO', 'TALA',
        'DRIBER', 'ROTOR', 'INIT', 'MOTOR', 'UGNAY', 'RENDER',
        'HUMANOID', 'KWAD', 'HELI 3D', 'PAKPAK', 'AKROBAT', 'ATLAS',
        'LABAS', 'KANDADO', 'HANDA', 'SUNOD', 'LIPAD', 'LARANGAN', 'INIT', 'MARKA',
    ),
    'km': (
        'កូអាក់ស្យែល', 'សម័យ', 'ទីតាំង', 'មុំ', 'ម៉ែត្រ', 'កត់ត្រា',
        'គ្រប់គ្រង', 'រ៉ូតរ', 'កម្ដៅ', 'ម៉ូទ័រ', 'ភ្ជាប់', 'រូបភាព',
        'មនុស្សយន្ត', 'ក្វាដ', 'អេលី 3D', 'ស្លាប', 'ហោះ', 'ផែនទី',
        'ចាកចេញ', 'ចាក់សោ', 'រង់ចាំ', 'តាមដាន', 'ហោះហើរ', 'ដែន', 'សីតុណ្ហ', 'សម្គាល់',
    ),
    'lo': (
        'ໂຄແອັກ', 'ວາລະ', 'ທ່າ', 'ມຸມ', 'ມິເຕີ', 'ບັນທຶກ',
        'ຂັບ', 'ໂລເຕີ', 'ຄວາມຮ້ອນ', 'ມໍເຕີ', 'ສື່ສານ', 'ເລັນເດີ',
        'ຫຸ່ນຍົນ', 'ຄວັດ', 'ເຮລິ 3D', 'ປີກ', 'ບິນ', 'ແຜນຜັງ',
        'ອອກ', 'ລັອກ', 'ພ້ອມ', 'ຕິດຕາມ', 'ກຳລັງບິນ', 'ສະໜາມ', 'ອຸນຫະພູມ', 'ລະບຸ',
    ),
    'my': (
        'ကိုအက်', 'ဆက်ရှင်', 'အနေအထား', 'ထောင့်', 'မီတာ', 'မှတ်တမ်း',
        'ဂိတ်', 'ရိုတာ', 'အပူ', 'မော်တာ', 'ဆက်သွယ်', 'ရုပ်ပုံ',
        'စက်ရုပ်', 'ကွတ်', 'ဟယ်လီ 3D', 'တောင်ပံ', 'ပျံသန်း', 'မြေပုံ',
        'ထွက်', 'လော့ခ်', 'အသင့်', 'စောင့်', 'ပျံနေ', 'စက်ကွင်း', 'အပူချိန်', 'မှတ်',
    ),
    'mn': (
        'КОАКСИАЛ', 'СЕССИ', 'БАЙРЛАЛ', 'ӨНЦӨГ', 'ХЭМЖИГЧ', 'БИЧЛЭГ',
        'ХӨТӨЧ', 'РОТОР', 'ДУЛААН', 'МОТОР', 'ХОЛБОО', 'ДҮРС',
        'РОБОТ', 'КВАД', 'ХЕЛИ 3D', 'ДАЛАВЧ', 'АКРОБАТ', 'ЗУРАГ',
        'ГАРАХ', 'ТҮГЖСЭН', 'БЭЛЭН', 'ХЯНАЛТ', 'НИСЛЭГ', 'ОРОН', 'ТЕМП', 'ТЭМДЭГ',
    ),
    'kk': (
        'КОАКСИАЛ', 'СЕССИЯ', 'БАҒДАР', 'БҰРЫШ', 'ӨЛШЕУ', 'ЖАЗУ',
        'ДРАЙВЕР', 'РОТОР', 'ЖЫЛУ', 'МОТОР', 'БАЙЛАНЫС', 'РЕНДЕР',
        'РОБОТ', 'КВАД', 'ТІКҰШАҚ', 'ҚАНАТ', 'АКРО', 'АТЛАС',
        'ШЫҒУ', 'ҚҰЛЫП', 'ДАЙЫН', 'БАҚЫЛАУ', 'ҰШУ', 'ӨРІС', 'ТЕМП', 'БЕЛГІ',
    ),
    'uz': (
        'KOAKSIAL', 'SESSIYA', 'HOLAT', 'BURCHAK', 'OLCHOV', 'YOZUV',
        'DRAYVER', 'ROTOR', 'HARORAT', 'MOTOR', 'ALOQA', 'RENDER',
        'ROBOT', 'KVAD', 'GELI 3D', 'QANOT', 'AKROBAT', 'ATLAS',
        'CHIQISH', 'QULF ON', 'TAYYOR', 'KUZATUV', 'PARVOZ', 'MAYDON', 'HARORAT', 'BELGI',
    ),
    'tr': (
        'KOAKSIYEL', 'OTURUM', 'DURUM', 'ACI', 'OLCER', 'KAYIT',
        'SURUCU', 'ROTOR', 'TERMAL', 'MOTOR', 'BAGLANTI', 'RENDER',
        'INSANSI', 'KUAD', 'HELI 3D', 'KANAT', 'AKROBASI', 'ATLAS',
        'CIKIS', 'KILIT ON', 'HAZIR', 'IZLEME', 'UCUS', 'ALAN', 'ISI', 'ISARET',
    ),
    'ka': (
        'კოაქსიალი', 'სესია', 'პოზიცია', 'კუთხე', 'მზომი', 'ჩაწერა',
        'დრაივერი', 'როტორი', 'თერმული', 'ძრავა', 'კავშირი', 'რენდერი',
        'რობოტი', 'კვადი', 'ჰელი 3D', 'ფრთა', 'აკრო', 'ატლასი',
        'გასვლა', 'ჩაკეტილი', 'მზად', 'დევნა', 'ფრენა', 'ველი', 'ტემპ', 'ნიშანი',
    ),
    'hy': (
        'ԿՈԱՔՍԻԱԼ', 'ՍԵՍԻԱ', 'ԴԻՐՔ', 'ԱՆԿՅՈՒՆ', 'ՉԱՓԻՉ', 'ԳՐԱՌՈՒՄ',
        'ԴՐԱՅՎԵՐ', 'ՌՈՏՈՐ', 'ՋԵՐՄ', 'ՇԱՐԺԻՉ', 'ԿԱՊ', 'ՌԵՆԴԵՐ',
        'ՌՈԲՈՏ', 'ԿՎԱԴ', 'ՈՒՂ 3D', 'ԹԵՒ', 'ԱԿՐՈ', 'ԱՏԼԱՍ',
        'ԵԼՔ', 'ԿՈՂՊ', 'ՊԱՏՐ', 'ՀԵՏԵՒ', 'ԹՌԻՉՔ', 'ԴԱՇՏ', 'ՋԵՐՄ', 'ՆԻՇ',
    ),
    'west': (
        'MIHWAR', 'JALSA', 'WADA', 'ZAWIYA', 'QIYAS', 'TASJIL',
        'BAWABA', 'DAWWAR', 'HARARA', 'MUHARRIK', 'ITTISAL', 'RASAM',
        'ROBOT', 'RUBAI', 'MIRWAH 3D', 'JANAH', 'ISTIRAD', 'ATLAS',
        'KHURUJ', 'QUFL ON', 'JAHIZ', 'TATABBU', 'TAYARAN', 'MAJAL', 'HARARA', 'ALAMA',
    ),
}

#: ISO-639 language subtags mapped to Asian pack keys.
_LANG_MAP = {
    'ja': 'ja', 'jpn': 'ja', 'japanese': 'ja',
    'ko': 'ko', 'kor': 'ko', 'korean': 'ko',
    'zh': 'zh_hans', 'zho': 'zh_hans', 'chinese': 'zh_hans',
    'th': 'th', 'tha': 'th', 'thai': 'th',
    'vi': 'vi', 'vie': 'vi', 'vietnamese': 'vi',
    'hi': 'hi', 'hin': 'hi', 'hindi': 'hi',
    'mr': 'hi', 'gu': 'hi', 'pa': 'hi', 'te': 'hi', 'kn': 'hi', 'ml': 'hi', 'or': 'hi',
    'bn': 'bn', 'ben': 'bn', 'bengali': 'bn', 'as': 'bn',
    'ta': 'ta', 'tam': 'ta', 'tamil': 'ta', 'si': 'ta',
    'ne': 'ne', 'nep': 'ne', 'nepali': 'ne', 'dz': 'ne',
    'id': 'id', 'ind': 'id', 'indonesian': 'id',
    'ms': 'ms', 'msa': 'ms', 'malay': 'ms',
    'tl': 'tl', 'fil': 'tl', 'tagalog': 'tl', 'filipino': 'tl',
    'km': 'km', 'khm': 'km', 'khmer': 'km',
    'lo': 'lo', 'lao': 'lo',
    'my': 'my', 'mya': 'my', 'burmese': 'my',
    'mn': 'mn', 'mon': 'mn', 'mongolian': 'mn',
    'kk': 'kk', 'kaz': 'kk', 'kazakh': 'kk', 'ky': 'kk', 'tg': 'kk',
    'uz': 'uz', 'uzb': 'uz', 'uzbek': 'uz', 'tk': 'uz', 'az': 'uz',
    'tr': 'tr', 'tur': 'tr', 'turkish': 'tr',
    'ka': 'ka', 'kat': 'ka', 'georgian': 'ka',
    'hy': 'hy', 'hye': 'hy', 'armenian': 'hy',
    'ar': 'west', 'fa': 'west', 'ur': 'west', 'he': 'west', 'iw': 'west', 'ps': 'west', 'dv': 'west',
}

#: ISO-3166 Asian country/region codes mapped to their native HUD pack key.
_REGION_MAP = {
    'JP': 'ja', 'KR': 'ko', 'KP': 'ko', 'CN': 'zh_hans', 'SG': 'zh_hans',
    'TW': 'zh_hant', 'HK': 'zh_hant', 'MO': 'zh_hant', 'TH': 'th', 'VN': 'vi',
    'IN': 'hi', 'BD': 'bn', 'LK': 'ta', 'NP': 'ne', 'BT': 'ne', 'ID': 'id',
    'MY': 'ms', 'BN': 'ms', 'PH': 'tl', 'KH': 'km', 'LA': 'lo', 'MM': 'my', 'TL': 'id',
    'MN': 'mn', 'KZ': 'kk', 'KG': 'kk', 'TJ': 'kk', 'UZ': 'uz', 'TM': 'uz', 'AZ': 'uz',
    'TR': 'tr', 'CY': 'tr', 'GE': 'ka', 'AM': 'hy',
    'SA': 'west', 'AE': 'west', 'QA': 'west', 'KW': 'west', 'BH': 'west', 'OM': 'west',
    'JO': 'west', 'LB': 'west', 'IQ': 'west', 'SY': 'west', 'YE': 'west', 'PS': 'west',
    'IL': 'west', 'IR': 'west', 'AF': 'west', 'PK': 'west', 'MV': 'west',
}

_PACK_CACHE: dict = {}


def build_pack(lang: str) -> dict:
    if lang == 'ja' or lang not in LEXICONS:
        return _JA_PACK
    (coax, sess, att, ang, mtr, cap, gdrv, rot, thm, mot, cht, rnd,
     hum, qd, hel, orn, aer, atl, qt, lck, stby, trk, flt, fld, tmp, mrk) = LEXICONS[lang]
    pages = {
        'COAXIAL 63100': (coax, '>> %s %s' % (coax, stby), '%s 01' % coax),
        'SESSION': (sess, '>> %s' % trk, '%s 6' % sess),
        'BOARD ATTITUDE': (att, '>> %s %s' % (att, trk), '%s 7G' % att),
        'SHAFT ANGLE': (ang, '>> %s %s' % (ang, trk), 'A1335 %s' % fld),
        'METER BRIDGE': (mtr, '>> %s' % trk, '%s 10' % mtr),
        'CAPTURE': (cap, '>> %s' % cap, '%s 2' % cap),
        'GATE DRIVERS': (gdrv, '>> %s' % gdrv, 'TIM1 50kHz'),
        'ROTOR OBSERVER': (rot, '>> %s %s' % (rot, trk), '%s 10' % mot),
        'THERMAL OBSERVER': (thm, '>> %s %s' % (thm, trk), '%s 8' % thm),
        'MOTOR CONTROLLER': (mot, '>> %s %s' % (mot, stby), '%s 10' % mot),
        'BOARD CHAT': (cht, '>> %s' % cht, '%s 01' % cht),
        'RENDER': (rnd, '>> %s' % rnd, '3D %s' % rnd),
        'HUMANOID': (hum, '>> %s' % hum, '9.81 %s' % hum),
        'HELIQUAD 3D FLYING': (qd, '>> %s' % flt, '%s 4 3D' % rot),
        'QUAD ACRO FLYING': (qd, '>> %s' % flt, '%s 4' % rot),
        'HELICOPTER 3D FLYING': (hel, '>> %s' % flt, '%s 2 3D' % rot),
        'ORNITHOPTER DUNE FLYING': (orn, '>> %s' % flt, '%s 4' % orn),
        'AIRCRAFT XE AEROBATICS': (aer, '>> %s' % flt, '3D %s' % aer),
        'SYSTEM ATLAS': (atl, '>> %s' % atl, '%s 01' % atl),
        'QUIT': (qt, '>> %s' % qt, '%s 00' % qt),
    }
    return {
        'lang': lang,
        'pages': pages,
        'locked': lck,
        'sub_names': (fld, tmp),
        'pitch': att.split()[0],
        'bank': ang.split()[0],
        'gate': gdrv.split()[0],
        'marked': mrk,
    }


def _system_locale() -> str:
    """Active OS locale tag (e.g. `ko-KR`, `th-TH`, `sv-SE`), empty when unknown."""
    for var in ('LC_ALL', 'LC_MESSAGES', 'LANG'):
        val = os.environ.get(var)
        if val and val.upper() not in ('C', 'POSIX', 'C.UTF-8', 'C.UTF8'):
            return val
    return os_locale()


def _windows_locale():
    """The user's locale as Windows names it, '' where it does not say."""
    try:
        buf = ctypes.create_unicode_buffer(LOCALE_NAME_MAX)
        return buf.value if ctypes.windll.kernel32.GetUserDefaultLocaleName(buf, LOCALE_NAME_MAX) else ''
    except (AttributeError, OSError):
        return ''


@functools.cache
def os_locale() -> str:
    """The OS's own locale tag, asked once a process: asked each frame (`pack`), its buffer made a ctypes array
    type a frame for the collector to free."""
    told = _windows_locale() if os.name == 'nt' else None
    if told:
        return told
    try:
        loc = locale.getlocale()[0]
        if loc:
            return loc
    except ValueError:
        pass
    return ''


def _region_lang(parts, low):
    """The pack of the first region the tag's `parts` name, its language's own where that is Asian and not English (ta-SG,
    ms-SG); None where they name none."""
    for part in parts[1:]:
        up = part.upper()
        if len(up) == 2 and up in _REGION_MAP:
            return _LANG_MAP[low[0]] if low[0] in _LANG_MAP and low[0] not in ('en', 'english') else _REGION_MAP[up]
    return None


def _chinese_of(low):
    """Which Chinese a locale's parts name: the traditional script's where they say so."""
    if any(p in ('hant', 'tw', 'hk', 'mo', 'taiwan', 'hongkong', 'traditional') for p in low[1:]):
        return 'zh_hant'
    return 'zh_hans'


def resolve_lang(tag: str) -> str:
    """Map a BCP-47 / POSIX locale tag to its Asian pack key, or `'ja'` on non-Asian locales."""
    raw = (tag or '').split('.', 1)[0].split('@', 1)[0].strip()
    if not raw:
        return 'ja'
    parts = [p for p in raw.replace('-', '_').split('_') if p]
    low = [p.lower() for p in parts]
    if low[0] in ('zh', 'zho', 'chinese'):
        return _chinese_of(low)
    of_region = _region_lang(parts, low)
    if of_region is not None:
        return of_region
    if low[0] in _LANG_MAP:
        return _LANG_MAP[low[0]]
    up0 = parts[0].upper()
    if len(up0) == 2 and up0 in _REGION_MAP:
        return _REGION_MAP[up0]
    return 'ja'


def pack(override=None) -> dict:
    """Active HUD lettering pack for `override`, `COAXIAL_LOCALE`, or the machine's OS locale."""
    tag = override if override is not None else (os.environ.get(ENV) or _system_locale())
    lang = resolve_lang(tag)
    got = _PACK_CACHE.get(lang)
    if got is None:
        got = _PACK_CACHE[lang] = build_pack(lang)
    return got


def is_single_cell(text: str) -> bool:
    """Whether every codepoint in `text` is guaranteed single-cell (ASCII, box, braille, halfwidth kana)."""
    return bool(_SINGLE_CELL(text))


def _char_width(ch: str) -> int:
    if _rich_char_width is not None:
        return _rich_char_width(ch)
    if unicodedata.category(ch) in ('Mn', 'Me', 'Mc', 'Cf'):
        return 0
    return 2 if unicodedata.east_asian_width(ch) in ('W', 'F') else 1


def clusters(text: str) -> list:
    """`[(grapheme, cell_width)]`: zero-width marks bound to their base, CJK/Hangul width 2."""
    out = []
    for ch in text:
        w = _char_width(ch)
        if w <= 0 and out:
            base, bw = out[-1]
            out[-1] = (base + ch, bw)
        if w <= 0:
            continue
        out.append((ch, w))
    return out


def display_width(text: str) -> int:
    """Terminal cell width of `text` across wide East Asian and combining South/SE Asian scripts."""
    return sum(w for _g, w in clusters(text))


def pad_cells(text: str, width: int) -> str:
    """Pad or trim `text` cleanly on cluster boundaries to at most `width` terminal cells."""
    out, used = [], 0
    for g, w in clusters(text):
        if used + w > width:
            break
        out.append(g)
        used += w
    return ''.join(out) + ' ' * max(0, width - used)


def _glyph_put(g, text, row, col, shade, inks, cw):
    """A letter as drawn, with an empty place after one that is two wide."""
    text[row][col] = g
    inks[(row, col)] = shade
    if cw == WIDE_CELLS:
        text[row][col + 1] = ''


def place_centered(text, inks, dots, row: int, cx: float, words: str, shade, *, dots_x: int, cell_fn):
    """Place `words` centred at dot column `cx` on `row`, keeping wide clusters un-sheared."""
    height, width = len(text), len(text[0]) if text else 0
    if not (0 <= row < height):
        return
    items = clusters(words)
    lx = cx - (sum(w for _g, w in items) - 1) * dots_x / 2.0
    off = 0
    for g, cw in items:
        col = cell_fn((lx + off * dots_x) / dots_x - 0.5)
        if 0 <= col and col + cw <= width and not any(dots[row][col + k] for k in range(cw)):
            _glyph_put(g, text, row, col, shade, inks, cw)
        off += cw
