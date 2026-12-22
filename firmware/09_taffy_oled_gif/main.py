"""
永雏塔菲（哭哭 -> 见钱眼开 $ $）0.96 寸纯白 OLED 动画播放器
由 convert_gif.py 自动提取生成（61 帧全速 64x64 动漫线稿 + 同步动态 HUD）

接线（PY_YSU_F411 SoftI2C）：
    OLED GND -> G
    OLED VCC -> 3V3
    OLED SCL -> B6
    OLED SDA -> B7

按键交互（板载 K0 / PA0）：
    单击切换 3 种显示风格：
      0: 漫画双栏模式（左侧白底黑线塔菲 + 右侧同步情绪动效）
      1: 暗黑霓虹模式（左侧黑底白线塔菲 + 右侧同步情绪动效，纯白屏最护眼）
      2: 居中纯净影院模式（塔菲居中 + 两侧同步泪滴 / $$$ 粒子特效）
"""

import binascii
import deflate
import framebuf
import gc
import io
import time
from machine import Pin, SoftI2C
from ssd1306 import SSD1306_I2C

N_FRAMES = 61
FRAME_MS = 60
MONEY_START = 26

# 帧间 XOR + raw deflate (wbits=-10) 压缩数据（15976 bytes）
_DATA_B64 = (
    b"jbINfNxHeS76zPxnd0frtTSS187aUeyRopi1McnGMUEJJh4pilFyDd18nNRw03adBnC5KVUCpYbQeCQr"
    b"jpJrQIS01205sAkUfFpOr+Bwe9OWX/nbCdSlOcSHQpv2cJqlDSS35YBC+DDFie77zszKsjlfa2ufna/3"
    b"fd7nee55Zmlp6btLp3/K+O2lM0uMP1p6OeLBl78XcSmsf3xw6XsJnwm4a+mZjyX8KOOmhB9b+sIH+N0z"
    b"S1/4I8anlpYuoxo/IHwN4beeW1r6jV2EP15aeucXCF9cevkeKnT8J4RU+K9eWnr5Jbr75ZeXXjr9vaWl"
    b"j2+856Xv091PffHgT596J9VYet3pL1y1tHRw6d/+dOkjAV9c+srBlw8uPfXi0vd3vby09NyPl36yifDH"
    b"zy2duf8lWn9v6eXLf7K09CJV/fwVS0svMO3S0tJPGZfO4ovPRHwh4F8tvfDUy31LSwu7Xnhqifqj9MJT"
    b"i9nSyxAvPOXF0tIPse97oPOl01u+WyB46Rv/37Obwvt/efHVv/TS0g9//vEXY72/fvG/UMWXnvnrn8T1"
    b"//Wer/8Svf/5T+2M63d8hM4/9tI//MJXDi7lpaUzH/72q38pL/3wxg++sGnpqR8vvbh05v3PPPXjl6jG"
    b"9/g6s6X3Z/qWXuZ+neyn9y49t/SyxsGDB/2mxdPIDu7K8tIZZLuQ/fgMo89efIlwk6epz6A0GLGoDAAp"
    b"MYvwUYq/DSTSx0QQOO/T6KJLPwJ62Ga83epuWx/xKH31hyv00bRBP3SqTkvB78tlxM4q3hvPkPFhYXg2"
    b"bpRQ5OO92J0KtbkxtbMadd5qprZ1pk6lNsQ7y/PIldznqCOWGZzzifdfCRkYXppHHfzKKwLih5i34amG"
    b"Vee+Xxuxu13r9uk2TKXMdREn27Fm/03hQI7Xg4CX1KXFz3WY5jwrTL0s/eOZmeEqYtUhHBxU0xiFmCt5"
    b"gcmWPinOiHz68S8pDLqDKP0Tk/hzNciy0mNNGqpkaMHRRlCJRTHTUIz93ieRfBhcdIPgYM7B5Cm7bVam"
    b"xMGyv7w5FGSAq589g9ZntZykv81nZT8naNuSNZdTaZ5hQfmQM1tSyMPdosYY1yLcyhWloiFJGvJNmJgL"
    b"tFRggHHa57hP3HHWA32e/9qtRJP2+50MmYSWIVWQK/LEV8ybZTB65EQlbGcSsVA34fUqzlm7lIPGXMSj"
    b"10UV3xVzgIeiPvK2fgfHb2KOFA9Gy4bKArNW9FG2VCDUHMW0f6Uv2o30fLwypEsd+NlGDeLM2PHA/H14"
    b"GTWlULFnAsZkiulupJHaxM9qF4RDxbmISGu7jGbIh/sNxgLd7/FR5Z7oOw50zcyBNRSCbUn1IBSp4mnq"
    b"YfpZdNEGfsvDCHo7THclKzQMwTlrjnhx6iQTdMLTozZ3vhExQXUvE3kRK/DhcDSNZYOppP0UPWHOJk3i"
    b"v/UxHDcKaNNpZD+IW/bssQh/jZUVaiPhXGqaNOPe3evp1o4krUm9J1Pj1hG6O0XlCrFy69a4P0uDOYVC"
    b"Kl+GdOx/DcWB2DPUEy4MDeviPdPiJfWoqZmgR6+KM2ezYz7k4AfXes26jFr2QgntatETz6jFbECQpCFn"
    b"3icci0hTaR+V5LXOE/qYC0Fo8kiuksdJJs7TVraiQ5tT3oIbxOjarmJzUeGwz72eiD1a3fNbwrdGPWmz"
    b"LsW3nOKr0r7U/MxAzHf9Pob/xQ8VcpJeczSVWuG6jJRydL+iJmcvmITLlUwKSeP8iEUgA3EBlRzbk/aH"
    b"Y3tdiUu9ygYWqRGRaax4Tc+LMdWEzMPTBX02rNqEMLLBh2IOwprq5yZor4wNjTLtzmF3fNaHFn48tvJ5"
    b"wjEYH6mYPM3BSK9VHvphBy172pED9xhoBbewm3AN/bwj8kLWiL4+SveKXOloFDFrAttIQkm+Y4b47qd7"
    b"dMfeysK6ArZweyWxzke5IvVZKBsNkk0qO6wh2tS+bDkYxII6qmbyqRP3Ymi6Sq7ES6i0fAy4zKddfdZY"
    b"L+KMWD6iz4hKilf1coLOCT2qK26f8yP+Pn4ejZZMv6vxXKtzAmVVRUb/VfL/bHJhDO3L8M5SLmAFjCoG"
    b"8hXlQ3hEjJd60IZyPYfP5qCLoeLYrI8oYwfvEoqINhJE+yx9zX7PA5vpd89CZMR//Y04CfvOOXD0W9Bj"
    b"Qb7X6fc00yPWY0do+lmI++rAziGqP0B3e708NQShaZpceio/kQaeLSMIsXkOYHtvqsZq7DczG+Yu7ZgD"
    b"vihTBmKcER9x53Ns6SUUZ8LacCNP8lv2X6qUAjWU/B7W0RUdApCddTB9ku/1+rnbN8qonkxzfFnEaN4x"
    b"FyP3/I3dm2Fd1pE4T7diCuGIKDVseJI4owEZUbHIeRDKAXQlGqVVaKBJQW1YikA7U5GtiuyxmnIQ8tBt"
    b"nnVjOhtpjcmzMXUxB8skWyEH8UEnKemj0qIR1VeNswoYyshAFCHMZfdE+bniJrrsdtPeBI1O/D9Bvepl"
    b"Wpc9WuycoH/a8S0FQfmGj79hqcIt9HuCXj6o2Bj6czwhPSI2cT7C82zq5iHaMchy8m3C6JBJF4x13et5"
    b"AC25onJRGNktZ5OvdvTcNiLdkJWo4O+n7YfTvon6SX0THe5AQatEuBhjtNxCd3XnqcZ4bT3fpX05bvJw"
    b"JT0lfQy6Riq5gk2tFvFCTg3hGm0tozpsghKrfVRk9XTEHqGSQjLq4ZKSTkT/c9RU2q+nHAT/6WzNShno"
    b"sOkj2q5i9MZSDjCTckDrvTMpYvfFPYq1WKSjGi1oX3hRSaozHstitaA9vX5LOdoqq6nF3pRanrAVserO"
    b"sT/hTTBGHuF+BuJ0UjtGPdDln76xIjGFBbpJ7dEY7oq+0qbltmgmfCQ2EjekS+1K3O98MpTcwgON5Sjr"
    b"jZFmKtSMWLbQHIjeVNrHHjrYPjQ9G7xwO5xuxIyk1zL+CgvNDTfTwJUVfLWKCpBXjtFI+KRMQEW1aitz"
    b"4aXZwUhXIwpjW8ENW4yIW6JG1jWi6r9M64yLUSFWbCjlYDpyFGPEcp0i+0doQXsP0t39XYa0sUjrk3Ku"
    b"4HUYXXFCPFyZi3gc410qW6H9h0t0TF0alwIjXH3irO9onGM4dHOlX8O8r0NLE+zWMUh8n6M+JKwNghhb"
    b"V4Ga2RoLGTW8IhbEJcm7HISBtF9MEx2J4Hezf5B6gJRiuq92EPP8rh0yoxNBrcusmQtWhfVyMrsZ016m"
    b"bGeh6WxciWVW9DRDoxaHb43GHOT1GIN8NN7wjKuiNYF0PYnVFW5/jFTjQEgHzP7QXri9eehlz/Ap7T3a"
    b"Cj7bT7rIIW+wiMDHbcSciJAYYnw2IA7tof4G8vAMTTALWR0jN7ciqxOJUY1CJwTalKEc/+rlRyEHkp3B"
    b"IMS7KA+a6L8n+bydKmCK/qiingp3oG0Sq53G6WIrLuotGpbq1FsqiFh3JqhqXdIy5cXfhGW/mb2rj1t2"
    b"dP+WuG01wlqkPJyo+tB5IhnmPYeHfJc8FQpahqwM6yKtJ1HVcPy+rnViqVl/6eO6n+/6GFA2gSJUxFAm"
    b"goMTejl3ISy6UdScCA2K0GIeBjAtv0hQ1A3bCRdrCIguVsDnPTQbYxlF3wk5yEQjoHgkoYj7GPtLorGG"
    b"KL3JhXX2dcqD8ciepAvVNrIHO2wasi+RE71NZPc1AsnsvlGOPUqrj3J3lC66Ddgwi1L9u7Rum97Ft5AO"
    b"ytTchSxArYoeHpxjyp19HYInalO15wn3cnVSpEGHGfle50tUWbN/nLw8+ebORRv2Z4kxDZR9xhuvOeim"
    b"1iYpFP2zXqL0RWCISdKz6OvW1l7LEUC9aXmauh1LsWpFPJXyNhbQ9pRNWMoqebGrY3Hq9R4hBxUPb+w2"
    b"tnW6A83xoZkMI1HLDSxVGCZHuZvwuper2FxXsI/iYHUZewpl1OjhnCmib1FlulFBdrpSAiEW+142hrAy"
    b"xgMXMSjy4FvlkTwIU8wYh1AM+wJZFlFkUTBxiFF7yIQzPCBZkfFgq0jsbyGoXPpbwl6HwjtpsN42Clt9"
    b"uF+6KhYqrCUC1qA02Aa20ZVeChiN2ZuRjVWDwcseo0vA4M2fJ9V+t3bR2N/Qq8HaFjwY3o/yIc0xhcwz"
    b"thASOEnVOKl1qs7MdPK5yl+UoBpfPoH/yedAzEN2K2GVcuBbFbQaZLCuCbbZyGYxXNzX0APxiY+N6r/l"
    b"2X/bTn7vQ0i3kDFfYjb57uOx8DMBi34CuLdFGRv3nmwYNb0Q1zTRqJW9cE3pa3DCOZHXuBq2dVAJBA6Q"
    b"UA7K7VrMlqb97dhE+OFi3ZQIzaZZ6l16n2HfoegqPa2+H7bTq1G7LrSHLETM7osoSolYIdEsnYeFJFEh"
    b"TOCxOqwcWxuwfEvcX/WLCf+Zc+XQ+wchX6i8RLizid5/w3bS//dy8C0Gt0YBR19HSk2SkCVy8l5a/+EC"
    b"8IoOblpNuRBn1A3Fk1R2sNLOdgC58A4XclvlsDoxKuYiVMpatCCzQpIrPuYB3O00/XmuFtf8sQlNwrAv"
    b"niZcT9m+zyvSnnIw1TqBGperz5GafUvTeoGtHN6+8Eh4pTu3kn/02C1EGR+RwX9M00hkfeYGuLIvWBV9"
    b"z8cDrj71Aw4Davmrgc/nMKbPY1cHzqyGJNkOLpZyqiR3dbIT0x7tTZ2Mg2PJ513zEG00pLeg/4ZxL/VS"
    b"LLaB0X6frxnUHvC35xupUR92237g1XHaNKyJJIGEw+etV2D5HMzR/aiEMmE1PLCoHo3r/tSnNhHXtblU"
    b"d3OsThFhH4E1XUrRCUf6h+azdEgzt1lvRwRFM3WqJyJVii8PXWb9CbtJlY44VdhSESe2Xc6d9HvxrBI/"
    b"++mjVm+H82/szmbDrC5mDNZQTodzzEfW9s7oe7eHjftSuthD6oiue2EgXks5CKNey6MXgVGuR789E6ee"
    b"PihSlj5f4YNYpm7jOV2OxQNDnfI8RDcdXR11mEPdoFyJj4Mwy/4Nn/UxoidVk59no7ICXeRPdTakgUwj"
    b"4ivD2Da6Q/fqR+OjofS+kXLQSBEynIMa0HSxe+vmqEbHBho42c++r1VW84Ur4YttbkufJoRPOfBoMVMZ"
    b"OpXJHR5DsXxEX7RU9HtRRhTV/5HvSMR76eJWur8dSREXtIm6ytwVToVB96UwJp3aSY5G1+f5hDG1cmIy"
    b"uq3viNObY9FDtz11iQP15anRsikyBsXGmYnXbCvmwGfBZ4ndyW9WE1fFzGIDMMv23o6omq0lE2updC35"
    b"b87zGWf5hM9Iwh1dH5NMYU5qdilWHBDf7JycU13OAYVuX1fgFMCWjyQ6m8NUOsVCT18blNA68NNwgb6u"
    b"+DhYJVpJQSHGMmimeULNlquw7kExrGV6IqBj7SkTx9yYR8w6P+t/tO8G+ruXx3NGBi30fFJoKigznI+6"
    b"kNv1DRelarhzlBOtlIM73bmx7+xP1x5O+NEUMgNR5/4mlgix98zHrnQDQu1LHTABFyTXfMXQO47WeLo9"
    b"peL9qoJkCav/vcDr8/C/LUjX91RIONTsufdU93a6KFKqxrsX5vlSPe3TZ3JF6sj/VACet/ppXQ7TxsIU"
    b"eS+Tkt2AiXwlwxX0g+ukZaF76FTE+XRhc8LKz8S+O65fHruL7W6cz0XhZLzhErsWzsnB8udk90e8J/xi"
    b"GuL5gENOhhl64VY2IOLar5Dz7KCiQjfl2fo3mTh446HUWdG/SK3sfsZnc956OKHE//SznIdEtL5S9RUf"
    b"Y+O0Y2nd0qlZEsaqyNKxjaORA88rJvhwQmOIzwfgaj6Ktpr++G4hFZDJEjGfZH0+TbYjddyQsNfHaImW"
    b"ifT3phmuOBWxlJ+l7ZbD/jrmak0ibKIjohuErh/CxWLDiVUxbc924o9Y2ktt0zOdGkwkNaNuj/p7Q9eB"
    b"/Dna4Vo789i4aAnpVy01XB/ndxtILHrrNCbDVPT7dj64OlE7ipnQfy999Rj4c4IrfibI/8tY7SrVOieP"
    b"MRf2/BAY9J8X3CbOFbB9jvArbAi2Gi1tuOvDAHY5zpSDqCxkfl5Tt8xIh3j2Q620ZjmBaZuYJdrCY0VG"
    b"3bn15uKVLl3rHFZO3K05u2LDrNQttVr2oRG+s+WHNnQqJp/78BtOhr0tKSGNRGb7ci0ZmG1Y9seZlYQa"
    b"XI52jmGa92zl3KGFOk+Ec1D+d/a7DYRbnquMlcG3qDfi+y02uj18NgrnKHWjOtcun77cLDc7rkNAjELD"
    b"xv12Oud70p2bobg4J0HnJzEYa849m0zYn2ySuJrOeJAJYkVp4PrTy9NTMLRYjkWed3VnUkJ0uvvRGzef"
    b"ZLOhtvD6HJ0yDmaoOcELbE6zXAauYwXy0+n+rdZzT7HzrO3hboO/qfjAsmNgiy3lwLHWjVSxhcJZ71K8"
    b"l7H/vLU9by398rq8Eqm0TGJWUzBrCS9Icg3oaK6OgcaW5PsWlZhOxotN3rdaT23mfjL6jCH9+N1MPtcP"
    b"aB8ycmotl6PG5aiwLwRoewqD4mqixSLUWG6dJlBhIpF8l91ZrI0ZmGxG7Oc10/BvRsNTC3GhNz4kzTRd"
    b"uCLxBFf8kbfzXG24Md2N7b9LrpxKifx+Wj8fuGR4c6ij8LXku04piDko0US+lePSfMYzmSKXdQ6G/ghl"
    b"CU8PiEChlfwxNCfiAN4ZiAaGQ8IsYtKGYXOS11u4NnvQwrhdp3H+R+B/9BmOgcKwj7jyY1M+AvpgJe8V"
    b"Vh7yxCkfa5PvphvC4LtB3Uf/65tTfHnyhoK7kZeDobzAziMj/eFVZY4v5NiTdP906rUHmGccTEkd8THt"
    b"1cQ8sUDNo+wiBkNqiZb2Z+OeYSfqfElYV8/TtvdcQrhhdku4fH9wQnYHHWq2Y5lW0nVvBNVMdScClJPv"
    b"CrtT3WhAlVkOkkpOhMF4PMqrNDRdyK13WxGVaoRpXJOSqubD9E4GH/sje76tWUkDFda2qRVfG2qWZ+EP"
    b"J36Hk/vFlTiQEF1MKgbGMQ8Bh1zyNY9r2Q1SCz3RZWjuva6JnhXCAnVUku9V3t+jUJXx1PDcs6gEQfuF"
    b"bvC+EEfcXCzQDCB2T8ZCn2wHN7A7D4HBldEnXJroDsQgxZ6cGw/DFSouMiUMmVCEnLyqixQDDayFsRnd"
    b"tBadUpi+3okTNE6FiW1jIZTR0Xai90cR9x2N+OiRWO94Jco9/gdx/+Fvx3X9nYjCvTm6Gny3aMDnIZiW"
    b"WtP/uVaLf6Pk83VxoMnRGJumuSV0MPwsUNP5stJnTQtjFqInz6txES+JdC7D//A1E1RLZsmE538yt/xO"
    b"rERiGFs2U69mVHe5VB2yy4nXTqU86BBgLqQS4RrDtpl02xcbfO7F7nTB83+m7VR4OGDDACjbONNAjnZi"
    b"FgiUuylw543i45buxrMds6DC6wuo2+pQv9qMipmpwA4nbbw/ORiIX2Kry1JHkQcjjs1TxgiHizEH943E"
    b"/OorkiqW17bQfEsgpm0e1lvIdfgmxS/EwDrbZqTZjEydK6mhLvME/NrE5sou+w4WQWsRtNF1GcwF10a2"
    b"woZl/we6OfBx32IZ08vkMyHLav3ZgwBddcn3YKBBMfmu0lV1MsgZ+6Te/FWeCKeRuRQKlzO6Yi2UHoPu"
    b"j22GXehh67HAuIl+yyYxVfwCrTCOTb7nJLsKa5Hm1YlxDI6NvjD2r0h7vHQpMA9ywNbQDjtS+Siu+btA"
    b"3LiQCvLzySiB/U9cif7flHLw22k9lwqviuvxWmxWfVMS4aGQzcwQa2dQXqCc9VnKg6PLOnGlM2tL9GME"
    b"2FaMYav/wDIKC6lFnMMwtRACCU+oxTnR1LdIIXAj9xfIhiOK4chHHGIcBh73MQePJ1EOJZwJ9x1m5uP5"
    b"zFHGdkSaQD6cbD3C0xGVPVFO8ZW4L95KX5mCYqw8j+LbYh7UGjZHqfKL1OAaOrqQ4i7yw+qiHKK9qzjx"
    b"jhySBPjVpzqcXWtKUxAtjI9mp0FSyIZ4nscuW/yAzZMdHEQF2ODxWk/PtMf6Tm0UaKO0MPpLi7Clf3z5"
    b"1MEzsH35axeWlrQ9eLrvm0tLc1g6k/ml//tktnQG+OChJ27+0W3A3oNP/MbiHoidp2dfcXQK2a6fnrpm"
    b"9PtEuM9fdG+b9BpGXyeJ/CCty8fwYEr2V4at4vR9KR7bbGs8j7oKPPAosCjtXJ/DrgUU5hv/TAflP4Rp"
    b"gZWzt223zZqsNBZraNL9RZTahgesCLq3E3ZV5btcHtnLcrQBjK06jan1Ek62UDkksT3F66uUg0F68ixd"
    b"3Sa+iWMmJqLSCCiLAfshhxiHkI0FthAB4cV0RBxPOZ5WMQeiEupjOvjcxrSLOcA4wQDhJ2Mh+SxjHTJj"
    b"/w2yK3j9PESDhdgIsSUGTP2di5RVzt+z4+V2WBvVYthNTgObOoer4hjUr3UU1t8C7Dpj9DsuhT74MvzB"
    b"v4ZaWqqNLZ3OzTNP+Y8v/aTT89hzeWnp75+2k+Lkp36nsyvf9cKTH3xN5yL3e3d85+iv5Zl/bfbsR3Z1"
    b"IDZlz+68kgbr++vZXYxXfOzUPetGCFedOlgig595cP6XVn0CyAdx69UUdHsAm2dr5ENuRy2FK/O20VgM"
    b"fEcGffB/JPNY8RGcA9Z+G02xCKFeScjCvt2TSMCx61kslOdrHhdTR72tiV1U0dTq2GlIp/oGUMPSKaNC"
    b"3U5NGPbR1kTuApamvVAYuvCj6KPzGy86A01E3jOwqNinu1MevoYgrzImyC11FF8qm4gmDDNgODjKK9Hd"
    b"dRPpYvK7O6UvpuColWNTdB9PP+e7e/yiCinSMhKhBrxfgNKRwSQ3MKh4njO0n0vsQoJHTOinlHfhvdKw"
    b"Pl7o7zYyIhBQI03IKpXjyvyYnLGN3XFwI9PdOIgLokZCKwYxXKgafukhxWvrsCxYKKG7V+1ZdQLRNHRX"
    b"X3nO1LJ7z5kopN7iAkdda4dt7cMNWxtRTEyb0MhmRvOoGq0sCkrrVEp4XEt5IEvDw74KNP1av6ETTt+O"
    b"FkPFxnkrxnAeUKyFXEBWbB5mUgmLLo9EW3nKwUxE/8kVyJ9Hkj0Xpxy8mOgsBHoQQ4x1iN9J94/mMQez"
    b"tG/K1LkVCxabIQcoNHg9d7s8xmoemRKkvx3bY/Alfp1X1SsZ74T4DBfeOYmrOIzmm9ALVHC2icqdVoFk"
    b"23EhXXBKmBIpVItuiJpxmmnWYZm0mnOrVTDRben6146R08RHz1obcmkb0Z5JmKoK9lFi2FLtdMilmxzG"
    b"OQFoRrjjFpKCLLh6Kmbw6JURDwwFLPjPpmB/Ld7X/5ze/7qJOGiZ3ZTWglc7a5q7mk1zwX+dnQ5aA89T"
    b"TDhUtiLovqJcSBiKQqNvYyjzym78NBOUypqU75jlYjJNapvSalNoW+GHl86eDTFS0/A50a0R7sU/s+K8"
    b"1o1nDBRUBDnXititKSz7c7aHoCKv9zoouo0MJsvQMB5qOxeh2FdcdA5tYxzG2IrbG95gHDjiNbehISe5"
    b"jkctTurHokGBwyzHxfrAyeqoPiajz7DBR5UEavB09LuS/N0JnQpO4tzP5XFfPJfkfS9Br4Z4nw7lA9/4"
    b"ldYqrUOYqE0/gUYIl66JyALKxwctt0LrbtSi0BUo4cOeP7utUtnlj4kLqc7xAijGmpQda+PjLsYmXiJL"
    b"NbPUeiD5vZg876e/EUp6T+JXI78NKaDY9zrEEdrcQz/L7HsV8nADmJeQJcIW0ZRHKSNESHyDadLDJ4Gr"
    b"Hfn5z8Bt36SNu6htZdJnX/Bwsg5zS1tBUCjWN83C1MIY1DYtNPlyx4UOb51SqNFQ0qBApYrHG0GWw6ou"
    b"ODXzs48ZEI8jraMh179r9joaEX/Q1BPzbwZ+0ddbs1uJh6rbma+SgpSPR5vA8JQOemScEsVaOFcMet+I"
    b"Cp+I1xvJa8G+43lKbsxo8Ii9nitH1GmtfUKZkPxXP4h5KK4wDlqkH9LSVMGchphjA7d2embZFEeUxByb"
    b"minOnTKFaHKFisUESTKOn1a1NWzDkAwyBHpxMDQY5YwyYT3t477rItDkc5+CQY/3MbbDf0jaPMUHzbgm"
    b"33EyxA7IaV9XIc5JLU3oecrCcmwLMW7zbyKy8vIOHqKbogr3oHjCK6MwiRudbGHy5NRWkBn1RVfxapGT"
    b"VjLmH+f3SmxHXrd6XPfCNkX9rYYkufVr0HWm5ec6psxj1PxNjxIOH/jsrTO0L+12QwRuLpsGC1Qo61vk"
    b"IOdX31KdpTwrfZuZgeufrDdrIfh1Vwse2MmhQLu/tiZM9QoTp/tXdmYWYhtPR79PpalNJZo4J8J2QT8Y"
    b"sKyzgDv0jUQjR1MHiUSLoscFfAgMWlGkzDpemx7U+FqrQk81Z52Njg8fDF0kRlN0Ko5/7eq1vkH42qIJ"
    b"uOF+ShHjIR3x+KxhrI3NRHQn0KCe69vHcXlAgS2EF5LvAU2wGHoK2JtH3++g/SJt3sYMqsTZRhzmNWn/"
    b"CRPxeHS7m4csBEJ6bsd5eYx9WDXmeniizXZuQnaoj7rzrWsXecKqMxv5wUIdRY+anayTtuYuVbG4CL46"
    b"uq1fzDC3ShEHCPXDC3x71XhVH2O+4xNbhrihxaQcA1brwb2T19O9MXXTnotof6Qqr1vNPKsbrvsVoj9Q"
    b"3XMdnWObqQUbW2ZvlQfy2pgwQL0qQh4ur4iYAx39/tOtwVd8updQUg5EQOEkT0vzCs9Y0G3HWA5+WyI8"
    b"0IRUmNd6HV90GhXPumgakzDXGpZ+WEKQGQx05lX4wcaHnHlxMuyT/3wb/bNwITLTCNEpQHvG1WOzYb2a"
    b"KAS0OWqeUYR1xbcoC7RuWupN7wIHmoTIKsI1dGkH3buQfG8QnR46v5TwUtpbR+82k9+3mNjzWnpzW4Hy"
    b"EBXC9DzwtPRwdG8/MIBjEA3hrHec+9kncDnwTthp1D3NX/xPFesIR/YatEkoXSXKZIue9SRXbdI+IHUP"
    b"pIAtTEiK3fzAVm6i1GyT7Z6bUCAHrKg0y45x6+VbeF+MDFnis3pW12WRZvuQbkgZBBqsy0DTXcNCf1Y1"
    b"o8GqakYIWtVBPc9rk6bR8TYupyoYB95mg89476q4P5rOg+9khNYhPnJOthGOeprsnoIkKYtwqSx76ELe"
    b"gDmCPPitHBuvjHSI92Z4zWUUrSUxlRsroT1R4UBUhLEBx7Vj1Md9Cgp8wHbeDU7IG8j3CvmLBcQ1GiHN"
    b"HFLGHmpjyOfVdFZrxT3utq4SWa+hvyETE3ixjXkwdHeYcIx0u40ak53kE31mgVPCVVMObiCT8R86I7cT"
    b"FdmziO1oQgxi4GKUuZ6skjd0ZYAeNrEO5VNcgmJ7iuSzPUNFNxfZkIzCK5KSVwLlpmF52nLEh3lIEvCP"
    b"ckWNeDof6BnSpImVl48c5n1t8FAYVPVTeRwleWgYsSMZzcVsyEMx/I4SRL9C3BtDcf2t5OMIYlvtg++Y"
    b"dD4opoO9nAcqV6c4ZUETrSnNtE2b0qaqE6lUt5XCio9GbBDIhKTGWFlwIIuPH4k4/URE+yXHx8XWP4Vr"
    b"JTcWsekSWlC46JyQ/C3WDMqMmvfoj9qIBuGTlAHCvlvIc8JVxCEjXE1ZzY4BG2ndcxS4gDwTe4FNzPAJ"
    b"4DJu8mngrcLBkum/SHFhS59Ee7MbgXiMB6lBPH2y6fwnIf8c9gCFpQRs2I/M0wi7t5IsZYNLbyDZqhUU"
    b"7/DqYY1L+g/44R7KhCIWsmWw5+2a1FBDcutEkGZ4cK0NQlUfjlmuxhAOqmTQ9iDejNys6B7lbXNRhfxc"
    b"GnRT5c098d4rStHIizEfyl2SjHiFZ7MhSvFasz8POPBbERsT7Xjv2FT0/9bR6P+OQVAUjO7tY+cmNUqd"
    b"6L94mgLVothd3MGRFlG+8/EjRZoOrb7iCX6ba3hlaMwiPCmUEU5nHfouCoED84lXROtCe5I9xCejDRWi"
    b"Yn1AE1WQ6VEWI4SsxtSj54VGN2CE6mwMM/Jc0ZAF8luO8+ipDu0FzY4AFV6T3+sYiYNgIlcC23hNXzex"
    b"7+vDPet6gVMaVt7luZ2ZXuMiOcVrFj9XxJvY1TULieLDVUor3dF1qryD3xArxWTDlwnIoyJMwNrqAnzw"
    b"n1Lg+VwZJi0MlaaNMJs6qwfKHInwo4zov0bIVRyNyvRyTHg7yjic8FVRZuzQLqBK+/xMShR0RKOV4u1J"
    b"XQnep7rGapYE2lDhVj4X69NsOo7iUUOakjcEMVc6UQ6dhJ8vBi/9NK9FK2eSkM51/UciGGNr0gQGqrIC"
    b"ZQ2ax5ej0KHuJDTLJ+hr0EQVeF89GP1WFNA67ckCrW8nxlTdkPk9Mwi+cw78KqDEz9YAOyEVen3IgaPL"
    b"158UEAdzfBfYUv5pW0wCr9M9DUlhHkD2NAnALlZL2zSGZaVc1pfInfh4oWqYkZHEbawaJHokM0xsqH1x"
    b"sUAcRqxQa2lUi4LCNo+tszUlypScBWih6MJD6kLFCRKFwWLUtFrsIbgaVcHcja6WGsFCg/lwYSCqbUyS"
    b"fSAqUT8c0SVlGjMuOrI7OVMPtwvBOs5S2MSkiraxoC74T9lw0ZNBAq01HN0p0gWiO5bNVYTgq89WYghU"
    b"OfHw7Fcx72ZBiphlH6Nj4cohDxxtQhcfyhV/xRRUEpWnxVoT98Oge2NdemeyqIOxqbE9GSYK93gYoh8+"
    b"Lrz3SGFlA/kOTe5pmPYw72/L6YpyKFth0La4k67dN3IqhdOKDglAVQXHCfJqeRTCeFEo7aO3/vXyKwqZ"
    b"FhUxS0lDV2RV6K6isvGjoYKo/YGkhVCYCecS9FpTykXkp4NoXmi94nVMfMhBJXJDb9xTH0xjU6oYzZfi"
    b"emDEBVRr4lpdkHLAb1T83a0umVCMn1EBpa4U+dwqHWwcS4+BAyq+KyoZ3KEFL70xTFCLSFTm3lZiHpyK"
    b"3gbs/lG/EDzOg4lYqUZ/Q1XGSjrPGiE/tYvZwEngGhYmh+k5GhD9PA3n7mSqPZzGmiAfSBR7eQqoDrUF"
    b"qikftF7FNSkPDSOGEXMjucYUW2k0goa08R2oAeBVws3xkPL4V6O3nwnjj+D2usy6Nsuu7Uac9T+amj40"
    b"cE0pWaRNweqplF0RraAk+BCV6Eg5PlLyrFmh4kwsq0up6F9EnByyARs3x/XdW0JfOVMOs+hA1LP6Kvod"
    b"SkpDTemC1UzYCRPdMe2gRlE7QVVcau27Ewn6WVSdyIdHQCENXMGMSLeiqnki7yP/YrKKke0oWlRMGjms"
    b"6ZWmvyIVL7YC1oZNQPM6ykPJR+8YDeUgIzX6H6Y95vZkwkcjGftWOudm7wTWC5q0TqyZxlo67xCWPS4+"
    b"fbMU32KZrRSPevJufU+cqDJoyfrJqL/3R4YGoHvs+NhaWmAPMKMxio1dV2QzZIbyq+LG2EjgUBakd5Bs"
    b"bTR7TBQlrTMrUiREuKf0avaffq2GqDN5mjHekAjGDnZjpKK89rgLXrwhpX77TfHCw68KKLZtaoX1htIt"
    b"MT2iDKFBY8IH74Ww3Lco3QiZpXjOhhyWhLXON4mKhBYLAu8K5Y5DeQqtGEM27aPDMyHnvtdXeDmjYuq9"
    b"GgpI9WMORMyBE/JshpbnQJyNPm10ExM+Yj4mrcfHPBBGV2rxvM9EOfuS/hcgen4BBZHdGUi9Bih43Gkz"
    b"xhVvNjBuuHAjEHHIKJcssKPDVbQzhSzwdvDcHnPYY2OpQHfNCY3KnMSQRdXo6HxgIKQDb4xxccf/NfwY"
    b"obFgZW7UjUCQNK+QxchGdFFfx+7qkA+lFfSAQKWV8gNTiHpUisgZi8qfFYzUqSW5VjsflJLEifE2k8d1"
    b"vFmooxp5osyS6uRB1wfSM+eLZHtUqsjzyxmo6SALBgWG4ogI2RZimr+Q5aPJqeA/dNc6m8wdS2uXTv3Z"
    b"VeivTcSKSVvVdJ4CXgtKTEEPpz1SEJlNnZJMRsUc8HAubdt01vbhjUC4o6wLoShu5gI/17HU2uH1ixaz"
    b"5NEoJWXdTZ7IS0F3SfIBOu3HXivLFJGxK7ymMfX7R5zuXwts1JBbN1O1pnq4dgvVb5qiebDJyo1X/jDq"
    b"XanT94AZuMiGeeqrbZXF0dmWPcEOfdUIQHfKFSkgJ1CuWpLe0zS3EOlcKhGUlIUkq+8a5tG3H5jgZNMk"
    b"1rmAvxNlFvWI8hOKgh6SrhmDSBQ2J2m6Iucw/Gmb7KhFEyfYahLAEUEMpRRZTi7/cUYozVJmrDTfpc3O"
    b"HB2+Vka8kOJ0knC9V23GdV6GddFjjHG1F/c9z5jjgdMRe+YSHqFBVnfwgKe8F9ron6MBSxbZR1vkexMD"
    b"m2M+sgWmWEc2TNMVDUVinpCu7COHtsNI92Vgh9LF/G1ABbqUvxPYcLxyhb/K42Bnos+vz2Fqn+xDZRHq"
    b"3ne/1lx5AAulxiu/85d/jnzfXLvVeGb6S6MP/Xs/ePDFD35j/DIcWf/S4LuLl2Ez7n3hgWLvrqPAS6cr"
    b"72P+7dNHfuE0+fqQG/3hzW8FPt06cM89h4HPf3/0nhcIv/+7jbc//V3g7es23PuVK4F3/OKG7f/lHcDO"
    b"rw00XvwKcMWRgZ17dwhsnFw3qCdoiHzzxte0edCRjZs40LikN2MHsLuPTheB1gdj4o/+XEDxl2/zjNmp"
    b"D+eMpc//aouf9V19RcArZd8ixCK+IbGTkpAtSmyi7Y1UsUg6n25QiSdR2jnI0atc8SXJsTK1E5iBb7Dj"
    b"ryOLlRAhAhLTKI35GcmJnZYhFAXBwXyvaUTUNUFlsQN6iPEaestjXArJOcXrKDzMaxfETCvkRZC15A8V"
    b"n2deHjOPec4P5J9QgY309w3GNkqDHULK5oNTVM+h0DdKKtVRKJEfO6ooZB8hv8umKMh/LWoS36KCqlbG"
    b"3ZSnx30ZWyg+drIa5NSfqIbEy9tgnYIX9frF6PFo+2PeZe8ta9Oma//VK2I9T9JJ7McUxOQDjcl3WIgJ"
    b"NHLiLYSab7YbEGbi4buPT0LcMbL3ib/XEG942HzxJsKhir7vl/dzI/1A43TAv7zoAEBWX7/uqMIrgH3P"
    b"T5JtUFNNHRg99p5gnBl9GwuK2qgK22InguEbySlLOLguoBjdGFDKDwYs4C10jQPyx56xjjs76O9gQV60"
    b"QM+lk3iaclBzUvwGXTpppNi0iOK2QYnsmTNXHC6S/wdePDqDGeF7NuUzWE85qID997JIOSiSZhUxHbxX"
    b"AiEXlEYOB32sjnhnWu+BHucxKlAzPg7gGQfiMeUEIR+Xk5ScFx6SxydrS3zjVWRdPz3YRvceoIvbPGlN"
    b"6wqNwtYECymnJJ0s6MhAzrLMFIFx8ptIok16+1oVdN8KvtTmC/QjFKjroLMG6+xg++GhvAubGy20ohwQ"
    b"R7pLW9KZXNNP0wOOK98PHOheO+5MTEdW0czZNiaRY/lqux6b0rd/E+VuyFt/Q9ByxMb3Jt6mGz6CmQyB"
    b"5T7MUNl0HEGYtGZp6VPgxmHLp/1PpNPLklobE2FhEg4jVaeSjml7xbpNQ/PuHfjZj+oykOR+xixaxoUg"
    b"PG1sRJiAj6WALAJBl/elt/upCBN8O9nIOEV+8+C/CVF6gvAeqv0cn9PhxYTXU7O76fckCX0VXZxsQ9c6"
    b"wIEmyoMUmBbt91KRVtWiROFpyYbKPsJzNUz2FHDlfVTkHz3ciXmNfVSsf6/FKAmuTmNIj1C2W82rKDLT"
    b"Y+yuQNXUJQ0ohJ5PI4/mFAJ5aOCA4bkfxH5B+ZSypz5MTeTYAy3uIPdOHvMPUzZ/p75Nf45wXO/ALA9Y"
    b"33FijCPkdpwA8f6Txg5JUSU9qg1PRvQsa+uSny2Uo1FuDF07MzrLXbgjRifj3VkTMKuOBBulrIXrVUY6"
    b"ruMNAb38ETBC+cUWoMYhWRW6uVBUhgg69Gv+6TGnJKGw1Hpm2g9ozGAnGy5m+HsWcobuTauK6BI7FeOW"
    b"LZiQS7EQMyg6CBtiEoGWyElj/vE1qPsSzjK+DFlk/D5k6UjIiyg8Sfh1wq/w2qP0NsLPOGjGBeJ/M7Xs"
    b"eJSvog75XuhR0jWvQ1cpbPlOq8oHCDe0qn1E/T+WGyj+HnC80NDZ2zw+9U8LdfFnHfjXzmPjr5wGKqea"
    b"fzP6G3768OKNF99/zejv/LLLIE4vXfmZqd3AqBrT8ydFG9LfMX+KR1vzED70deo/P+AebRMf0uUSR7n8"
    b"5Wn9lvuZ75juIf/xf8BoGjC7G+bLUW9zghWhLMyMO42jeWt+zmj8OqaGQFHrhbEiSIjmQ0HS6eavh+Wb"
    b"XS8U7RTqAAUdh6PPcjTlZnQwrncMhxxUVSUg5IcCetBaOXJ1nK9pL9c148Mi55ioSgX0e8iM8tET0FgX"
    b"zKEqCuPTPuTkdYzkYcbj8tvxeZ4LOGR43+IQszAGGWKuruUSx4CBlOKLOQeEH2f8HPBoWjMvzlfATxBy"
    b"n2cIiZegTalDX9x/ImKRv1o2rql/icgLb1C0LtRbVWsTKpRVk9FuLNch/ryMamEjxHMKVXk/xNBxWxf/"
    b"mAvfv1BvvOkocXb1T+86nk+jY/Le38smc7cPQydL2z/k3go7JciyCgznYOHknQ7yw97+5BRxm5f463Yj"
    b"6Lk9J0GGvL/l7zVk2+mvj2t2SX9x3yTwWui/NHOkwynTM0oDDdmpntJ+jczi8pYLAjZaC1ymMXlbKDc/"
    b"+Y4YB62DzJJ87GElq3EpewMKrIt2Vi6Jju1Y5Rnr+LCHpXXx33d428k7F6HZiOq24JvE+nARxYz5axTR"
    b"GozOwXISM4Q8+owPAYqXUiGYXmm2ZifRlccE3kPPZbvhX6Ba2edq7gV6ln1e233M7o+BU4y/DXyT8QPQ"
    b"j0wQ/hlJQIgvAGOMv0+4h/BTHmNHCN9D+CTV/bNciC9TvUMO01+itSOvuY9rY/oEr5v0m9A3IO8ihr6O"
    b"Us4IV6LxChTgiLB9VLawSxJuwOp/UNhIjvaM/RM2Vkoot6/y1YP3nLjAr56v4+5nV7vD5OqGKVm5vWMw"
    b"uigOfsZt1xMQL5xsveuCBYjWHVMP12mOmxfNY81BZDc486Z3HyHN0Pjde0idGx9Y3PCCgnho8tTVH3kC"
    b"+LCev/Lwu4Cr6rpx+HNAfko3/ivdW988UGuQvO/u1AevIUFLqO+8Jvipd14QcG6wGA1+L7DWQgiKBfs6"
    b"++qAsvbagKr6N57dLOshx1i1cx1+dUC9qwllRVvrbaih6Iq4kLZ3+mKlNEXpaakKvuexcKCo0Z9ltY2k"
    b"2PDOQzojVJCU0CJmdamCfZlQg8UKVmdSgQPwxAjVOdrjc8b5ag7G36q05inu+Ldl6xk/BoOw9tpdT3if"
    b"13gD4Se9wnWk3/+bS/wbwk8lvI/MXEs4kQteZzvbAj9P/q5qAzfTerIFvJPWpgmMkrELZMKvEHZIw990"
    b"lIUq8DlPPlQhvmvRhzLEGw16CLP76xgggYcPHcbVKNiC/FvUhw7ZkcofdPZPDWGrGd3ZdD2+5lCaIno1"
    b"rN7n5+Wpq/SjXxC372tM9n+ngrG605gCvHJPg4whWmf+3XbgVc5+5FIK5JB21136zxD907jxlT8iG1xr"
    b"uPVu4Ndta+tdt7Pui9veMQO0cFfvINm0199YvmAv8K7OFb2bLBs2IDPP+NuXyGD7L5BcPZTuB17jMWgg"
    b"rvhTD2MgH/qXnLFUFS3G3sp/XCCtsXF09GnGnQ28FRfkeNqYy32tlbV0dZB4b8qrvaVdefYSqhKff981"
    b"HVSAi+//l3arovCjpX9FTRazJ67oJYnlJm/KwJ9kS5qSgHsKL2tDuKr/jLZ0Lnh8khUB1wOOsZb2atL4"
    b"SlpXyNMNhKsDqoBkGwr0RyHGWpr3SsKLGL3ARfT7VhvX++gur3+Vz+n3pwkzB/E04aoc2THCq3PIRVaq"
    b"gwJnvtBCIac8fJKGy2ktF1DyBQixn3IA2CyH2DRjpPwcdjf2eejtaJuaV1Yhd4rjLLyRuVWVi/1nh5oC"
    b"49fiW6Mdu7VWgXt2YVixMbJhBQ2h/rUVXFI9LrhXm0ZdUu/PO2f42ny73VxF9/7Od5oZXb2k3XZqAGg6"
    b"jGR0b0ezbaOOx62g+Up69yWhYOUrtC0MsjMkY5EmfGxb2OfEpU+IibJxoekf2HhLCmen4IwW0FbAaFBd"
    b"BVPhG0RBwlq2pIK3X/sEPDnUKX3b2BoEuWu00YGOCkUrpHCorDknERtAg04vDG3XlKcCFu4bDU8Ksx8J"
    b"uNr3gucv5ITUrOBKkNRcuCxgfyuTkqjXOgK9NNKFHerOSOUKtF9vhunxmlHiPg+sOwBUT5FupGWZ1nfu"
    b"BIbp/AeDNJChPGyk+xrZ6d6Assnh+jxUp3QEmEXlqccVxLNY87cvFiH+HJf53xxA8QLcajb5hhG+jVLZ"
    b"QuTOrPmARbHj73r/4Tq+9EN88R++LcRoC/q5W6uaBhr/tU5VkUPNg88WTT9w2/0/6BUC+Idv/6B3lvb/"
    b"87ufHRTrgWvvnR0RW+j8o9s2V74IDM5uu5R1ukbtv4brXN648S49SzpNHb9ZkJGl2szNwdDe0k3Bzb4z"
    b"t3gUnycr11JCSXl/iWMUrpozZp2qDegbTcaSRZ1xnVUG5Qb2Q7MPgi4Jm8KyOyYLpqbvYo9ft1Dc60nE"
    b"v6rIJ8l58Ti1Nw1kh03xA9qWB4sbCx9QV1H8pCiK3ycknigN+YqRJVzAS6wef6Nm1Md3N9lv3fl48B0d"
    b"0Q7rBRH814sIvlcWMRMwxgarH2NC5HEdqsQbdYT8rCF/2cJV1XjPkr+G6mwmf3EUGGCkbEzyI8rGCGGT"
    b"kmkkDboTwosc7Rpk4/gHKDwojD1dEPJalL9RKZlDF6A6n0nokh+1yCk9bmoz9tNGO99bvQyyeKM3v/Ya"
    b"KnwZquKjpOcg0foHIAO2/nQ/NSGa+35FK2o1su+VYIqXrP9TyftXv/+PwALUvn64qg7TwdpeqAHK7oV9"
    b"Gj30dLisNd2TXx0QsOwPTc6fGiIWs3rwP/shI0lx6daIo78bsXlrxFNzAUVHBcxypaEU+tjowhFsYv2I"
    b"8BmjBOldWiSZ3wi8h8IDc7q04I3C4F0//YSzCrX/88yj1mrWs0XcsA84rvfJ7LgSx9UBLBHN4+LuHpIV"
    b"PIFnY311b6B74E3NiNe3A+61nYgYB/lVfB/ysH4fZhKGeBS/Rkjn8uXo7yrSiquv/mjKxQdpvUC6fTDu"
    b"X1iiuej+Kkbyf4R9Jv0GslAek8LB0LqNQANNLKKtIebzAV7K939b9CuLwmopjNQoV0BTSFRqsNIKP7gO"
    b"a5Trcfrq4nq6fgxrv/r+Ch6tYpWcqHHwN2JEU3ms+9vf1hjxqDY/TN55DJi/Ix601pNygAJRHd+j5mc8"
    b"Nnx1t5rf7CH+8+OmSvcrxROmSOf6okP9RcoBfuFQPzjDjxVqaHCGsxqmmGpW9YhIrp2hKPyigyLNBr/r"
    b"A675jg247d64P7UdATslzckTnSI9vhvFeSkoybiQfHak4J1R19ICrWl5oGWpe7H0UYvVvqLfOV2zFWh/"
    b"ep/ex6zg1BXl8O7Qi6Qi5ch/8WPjgtZ+25+FQm60yY2ykRoiah8RLuCV3JywjGk2PLsBMwHfDikpj+Jt"
    b"0f/CdTEP6jnynHPxRaDMhp2gaUmXHvI55GLahbZVRhLoQopVnQx5VfL7SrTA0d0TvoFPoB5OHMg+mjgz"
    b"iv2X9/2F5+cFaipZL0VULLymIYuObq+SKGayXltHd2eEgbpPblgLzuBAiQSFdtOlrbQub72+dANT0qJ4"
    b"AzfUl6gx6SDHL5Eo0P2hzVIeByp3DGXl/43O3zCdhTnlmGQGhSdFNnszXHb/tPBsuJM6JllWImarIhZc"
    b"BxnloHh3K653NAP2m9GAvXpnwAZlNBiDPgaxVxa5kfKZYCEGUPCcgUnyfz1tG7KNBKDUZb6KSXh3P0ZJ"
    b"qVlzn29NozXj7vOeggx35DhNnztbuzeWvwmUAwtX54HEPKa6yEaKh6IhwqMD9nkOx1UrrF2B8XM4VOAp"
    b"FxK2Ccnn7L2UC8Zf83wGuit7qHvpEdKQc0FiqJPAqtyjSpau9pa54AK6UwfngXzfBuwiZk2a69YYdzxL"
    b"f0zoye9qnHAQ//vS4Z5rNeRnT0jhBefgl/llUaG/TBUrZLEYg6mu6vc9qvlErezGe2ZQbqj7jfgtlDqC"
    b"hp8doIJvOVmy84RvRwmGCmOkoLnhEVuYdLT+JxHW4jvDwtP9nlkvDlFxeT3VVzy4wwmagGfKaQDxQ6zm"
    b"eXAABRupy+g3SsSPpV1L8pQ5afWwFmn/gkzHNZnHuEaSa4THcNxJSb+y3NCyx5AFRGCEFvxAW4lBgLhM"
    b"o0qdiy2KAHfth5un3IiP4yDfx5i8Jvi+2UU6IrQzcFXBuX0CNTDmqPNtGqoZgv5lNK+1Ae2hRshNe4bx"
    b"FhxnFGsxBvJZ9NDJXMjPodJRwv/HTxfJX/nHXsqnCS+nZoTZPmq/g3NBzSjHxU4bVeJfplxgJ9CXN1Ev"
    b"cx6o6TrglTRkk9Vgd4nYO5gTaf35a8p6Wnvxvj+b5X15FNM8hlAY7uHpNdZLAaM1Vqsczgysn2W36uqB"
    b"29kDisyAxA0iL6NfBZNGri8M0QhSX1/CnEM/CiVB64HZkRJoHjVdzNxDQdaZnAX6O3fYz3qU5disKJBy"
    b"enq35aD8PMY7rM9cNpxH+0fmAxYuj3ko9s9BVWhiMw9FvVVWCbheyIBDJCjjzeQ7oXgEWBCzKHrk+6nx"
    b"KiqxhrCFQ6hNobdI2Hhr9heZlcdnKwc60+2Zg0fFGTfdlruM923/HprXUyTuCTYDlzMnWLdTs54OozEO"
    b"8RCYTb9VQmLqGHk2HuRB2mYkjyT5i3Gqwrib/sgiXJfqbKISJABpM8M1QGHGNsLtJNUkvRUxhmLMQW3m"
    b"PLRJGkL2XXEemuF8Da9p5q2+DkeTXEEhx0seu0/T2z7g2CARyXJxS1aEEVZ6jNGc8wVgmJrYYkaknhgz"
    b"vfriHpq6XCVDibA6UIYVqgZrMCw88a7+/UPZEOO8DLNKcwORYSqTPqNE9Y9fPwPCwRvGMqlYkOlC0ETN"
    b"FFmXnv5sIrhdz0KeYJSK/iukHCQRK0nqKuLFWhYFuzyL0t3oh8OFR/i7A/m493yzh0ZTJNCOaJaYIVNH"
    b"NKbIw+PP9n9kPRm3y2clhwnP5z6YwQmuidDf1wX7DbyaMqVof0MlmntNlYMh9lIQuONe1CXj0zABT+LG"
    b"gE+gPRPxkSLjBI4f5nH24Fo1F9bXFnj/jTgU5tqIQ33cuIgZTW3EBShWyEpKq6q0CP8DjUOSSCpqLOch"
    b"qbQvh85YesoDYV++iCb12eCacET0QsqBoH5X+Z2Qqx3uPkE6UoHFisZ80YmOOAwvkDUpiCJ7Xj6E4Uzd"
    b"9bnSJ6QR+Bj66kM92cPEzugJ6W+a3qaI+KPP+wNDHxqRZeuxpf0h2fOQx4idz3qe9HhF7aGZnls9Lp2d"
    b"xQ3f9tj68CH5OPHMPpvhPuJREUJkJ+DXQVFSBSqHi75F8wkros0oT8ckVw7Z4L85pNH7PBl66GFo2rj8"
    b"gbmAbvaLAT+e3eQJxbXY5zTdK8HNcyAV+R0rQsyGbzdSIx+nx3biiqPAbtGrD6lpXDPGh2PoZSQSFRcf"
    b"VSYdZ9DXdFz3Mxey/OL/Hw=="
)


def _load_compressed():
    raw = binascii.a2b_base64(_DATA_B64)
    gc.collect()
    return raw


def draw_big_dollar(oled, cx, cy):
    """在 (cx, cy) 画一个可爱的 11x15 像素加粗 $ 符号"""
    # 竖杠
    oled.vline(cx, cy - 7, 15, 1)
    oled.vline(cx + 1, cy - 7, 15, 1)
    # S 形状
    oled.hline(cx - 4, cy - 5, 10, 1)
    oled.hline(cx - 4, cy - 4, 10, 1)
    oled.vline(cx - 4, cy - 4, 5, 1)
    oled.vline(cx - 3, cy - 4, 5, 1)
    oled.hline(cx - 4, cy, 10, 1)
    oled.hline(cx - 4, cy + 1, 10, 1)
    oled.vline(cx + 4, cy + 1, 5, 1)
    oled.vline(cx + 5, cy + 1, 5, 1)
    oled.hline(cx - 4, cy + 5, 10, 1)
    oled.hline(cx - 4, cy + 6, 10, 1)


def draw_tear_drop(oled, x, y):
    """画一个小像素泪滴"""
    oled.pixel(x, y, 1)
    oled.hline(x - 1, y + 1, 3, 1)
    oled.hline(x - 1, y + 2, 3, 1)
    oled.pixel(x, y + 3, 1)


def draw_sparkle(oled, x, y, phase):
    """画闪烁十字星"""
    if phase & 1:
        oled.hline(x - 2, y, 5, 1)
        oled.vline(x, y - 2, 5, 1)
    else:
        oled.pixel(x, y, 1)
        oled.pixel(x - 1, y - 1, 1)
        oled.pixel(x + 1, y - 1, 1)
        oled.pixel(x - 1, y + 1, 1)
        oled.pixel(x + 1, y + 1, 1)


def draw_right_hud(oled, fidx, tick):
    """在右半屏 x=64..127 绘制与塔菲表情严格同步的趣味动效"""
    is_money = fidx >= MONEY_START
    oled.rect(65, 0, 63, 64, 1)

    if not is_money:
        # 哭哭状态
        oled.text("TAFFY", 76, 5, 1)
        oled.hline(67, 15, 59, 1)

        # 颤抖的 QwQ / T_T
        dx = 1 if (tick & 2) else -1
        face = "QwQ" if (tick // 6) & 1 else "T_T"
        oled.text(face, 84 + dx, 24, 1)

        # 下落泪滴动画
        ty1 = 18 + (tick * 3) % 28
        ty2 = 18 + (tick * 3 + 14) % 28
        draw_tear_drop(oled, 73, ty1)
        draw_tear_drop(oled, 120, ty2)

        # 底部文字
        oled.hline(67, 49, 59, 1)
        oled.text("NO $$$", 72, 53, 1)
    else:
        # 见钱眼开 $ $ 状态！
        flash = (tick >> 1) & 1
        if flash:
            oled.fill_rect(67, 2, 59, 13, 1)
            oled.text("$$$!!", 76, 5, 0)
        else:
            oled.rect(67, 2, 59, 13, 1)
            oled.text("$$$!!", 76, 5, 1)

        # 弹跳大号像素 $
        dy = -2 if (tick & 2) else 2
        draw_big_dollar(oled, 96, 31 + dy)

        # 四角闪耀星星
        draw_sparkle(oled, 74, 24, tick)
        draw_sparkle(oled, 118, 26, tick + 1)
        draw_sparkle(oled, 76, 42, tick + 1)
        draw_sparkle(oled, 117, 41, tick)

        # 底部滚动/交替文字
        oled.hline(67, 49, 59, 1)
        label = "MIAO~!" if (tick // 5) & 1 else "RICH!!"
        oled.text(label, 72, 53, 1)


def draw_cinema_fx(oled, fidx, tick):
    """居中纯净影院模式两侧的粒子特效（左侧 0..31，右侧 96..127）"""
    is_money = fidx >= MONEY_START
    oled.rect(31, 0, 66, 64, 1)
    if not is_money:
        for i in range(3):
            y1 = (tick * 3 + i * 21) % 60
            y2 = (tick * 3 + i * 21 + 10) % 60
            draw_tear_drop(oled, 8 + i * 9, y1)
            draw_tear_drop(oled, 102 + i * 9, y2)
        oled.text("QwQ", 4, 28, 1)
        oled.text("QwQ", 100, 28, 1)
    else:
        # 两侧疯狂冒 $ 和星星
        dy = -2 if (tick & 2) else 2
        draw_big_dollar(oled, 15, 32 + dy)
        draw_big_dollar(oled, 112, 32 - dy)
        draw_sparkle(oled, 8, 10, tick)
        draw_sparkle(oled, 23, 52, tick + 1)
        draw_sparkle(oled, 105, 12, tick + 1)
        draw_sparkle(oled, 120, 50, tick)


def main():
    i2c = SoftI2C(scl=Pin("B6"), sda=Pin("B7"), freq=400_000)
    devs = i2c.scan()
    if 0x3C not in devs:
        raise OSError("未检测到 OLED (0x3C)，扫描结果: " + str([hex(d) for d in devs]))

    oled = SSD1306_I2C(128, 64, i2c, addr=0x3C)
    btn = Pin("A0", Pin.IN, Pin.PULL_UP)

    z_data = _load_compressed()
    print("永雏塔菲 OLED 动画启动！总帧数:", N_FRAMES, "压缩体积:", len(z_data), "B, 空闲RAM:", gc.mem_free(), "B")
    print("按板载按键 K0 (PA0) 可切换 3 种显示风格！")

    # 预分配固定缓冲区（全程零额外分配，超稳！）
    cur_buf = bytearray(512)
    diff_buf = bytearray(512)
    disp_buf = bytearray(512)
    fb_taffy = framebuf.FrameBuffer(disp_buf, 64, 64, framebuf.MONO_HLSB)

    style = 0  # 0=白底漫画双栏, 1=暗黑霓虹双栏, 2=居中影院模式
    last_btn = 1
    last_btn_ms = 0
    tick = 0

    while True:
        # 每轮循环从头流式解压，仅占 ~1.5KB RAM！
        stream = deflate.DeflateIO(io.BytesIO(z_data), deflate.RAW, 10)
        for fidx in range(N_FRAMES):
            t0 = time.ticks_ms()

            # 读取 512 字节 XOR 差分并还原当前帧
            n = stream.readinto(diff_buf)
            if n != 512:
                break
            if fidx == 0:
                cur_buf[:] = diff_buf
            else:
                for i in range(512):
                    cur_buf[i] ^= diff_buf[i]

            # 轮询按键切换风格（带 220ms 消抖）
            b = btn.value()
            if last_btn == 1 and b == 0 and time.ticks_diff(t0, last_btn_ms) > 220:
                style = (style + 1) % 3
                last_btn_ms = t0
                print("切换显示风格 ->", style)
            last_btn = b

            # 准备渲染帧（暗黑模式直接按位取反，黑底白线在纯白 OLED 上超爽）
            if style == 1:
                for i in range(512):
                    disp_buf[i] = cur_buf[i] ^ 0xFF
            else:
                disp_buf[:] = cur_buf

            oled.fill(0)
            if style == 2:
                oled.blit(fb_taffy, 32, 0)
                draw_cinema_fx(oled, fidx, tick)
            else:
                oled.blit(fb_taffy, 0, 0)
                draw_right_hud(oled, fidx, tick)
            oled.show()

            tick += 1
            elapsed = time.ticks_diff(time.ticks_ms(), t0)
            if elapsed < FRAME_MS:
                time.sleep_ms(FRAME_MS - elapsed)

        stream.close()


if __name__ == "__main__":
    main()
