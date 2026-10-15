/*
 * track.c
 *
 *  鍩轰簬鍑犱綍鐗瑰緛涓庣疆淇″害绱姞鐨勭幆宀涳紙鍦嗙幆锛夌姸鎬佹満 鈥� 瀹屽叏閲嶅啓
 *
 *  鏍稿績鏀硅繘锛�
 *  1. 缃俊搴﹁鏁板櫒鏇夸唬鍥哄畾甯ф暟瓒呮椂 鈥� 鎶楀共鎵拌兘鍔涘ぇ骞呮彁鍗�
 *  2. 鍑犱綍楠岃瘉纭繚鐘舵�佽浆鎹㈠彲闈� 鈥� 鍒╃敤璧涢亾瀹藉害銆佽竟鐣屼綅缃瓑澶氱淮鐗瑰緛
 *  3. 鍒嗛樁娈垫悳绱㈢瓥鐣� 鈥� 姣忎釜闃舵鍙悳绱㈠彲闈犵殑杈圭晫
 *  4. 鐜矝鍐呬腑绾� 鈥� 鍩轰簬鍙杈圭晫 + 瀹炴祴璧涢亾瀹藉害鎺ㄧ畻锛屽苟淇濇寔杞︿綋鍦ㄤ腑绾夸笂
 *  5. 骞虫粦閫�鐜� 鈥� 鍋忓樊閿佸瓨 + 娓愯繘鎭㈠
 *
 *  鐘舵�佹満娴佽浆锛�
 *  NORMAL 鈫� ENTRY_DETECT 鈫� ENTRY_LEFT_RISE 鈫� NORMAL
 *  锛圧ISE 闃舵鍚堝苟浜嗗師 PEAK+INSIDE+EXIT锛岀洿鎺ュ惊宸︾嚎鍒板弻杈规仮澶嶏級
 *
 *  鍒涘缓鏃ユ湡锛�2026骞�6鏈�6鏃�
 *  浣滆�咃細22726
 *  閲嶅啓鏃ユ湡锛�2026骞�6鏈�24鏃ORNER_VECTOR_MIN_PTS
 */

#include "zf_common_headfile.h"
#include "search.h"
#include "track.h"
#include "stop.h"

/* ================================================================
 *  鍏ㄥ眬鍙橀噺
 * ================================================================ */
int16 deviation;      /* 鏈抚浜ょ粰鎺у埗渚х殑涓嚎鍋忓樊锛�188 鍙ｅ緞銆佹 = 涓嚎鍋忓彸锛夛細
                       * 鈽� **鐜矝鍋忕疆宸茬粡鎶樺湪閲岄潰**锛堢 6 姝ユ妸 bias_to_apply 鍔犺繘鏉ワ紝
                       *   2026-10-12 鏀癸紱鏃х増瀹冩槸鍗曠嫭涓�涓� deviation_bias 鍙橀噺锛夈��
                       *   涔熷氨鏄杩欎竴鏉″氨鏄�"杩欎竴娆¤杞灏�"鐨勫叏閮ㄥ亸宸� 鈥斺�� P 椤� /
                       *   鍩洪�熼棬闄� / 鍚庤疆宸�熷垽鎹湅鐨勯兘鏄畠銆�
                       * 鈽� **D 椤癸紙kd锛変緥澶栵紝瑙� deviation_bias**锛氬井鍒嗗拰鑷�傚簲 kd 鐨�
                       *   骞呭害鍙敤"绾浉鏈哄亸宸�"锛屼笉甯﹁繖閲岀殑鍋忕疆锛�2026-10-13 鏀瑰洖锛夈��
                       * 鈽� NORMAL / CROSS 涓嬫槸**婊よ繃**鐨勶紙绗� 6.5 姝ョ殑鏃堕棿婊ゆ尝锛夛紝
                       *   鐜矝閭ｅ嚑涓姸鎬佹槸瑁稿�� 鈥斺�� 涓ょ鍙ｅ緞娣风潃鐢紝鍒嬁瀹冨綋閫愬抚鐨�
                       *   鍘熷娴嬮噺锛堟护娉㈠墠鐨勫�煎湪 track_raw_deviation() 閲岋級銆�
                       * 鈽� 渚嬪锛歳ise / in 鍥涗釜鐘舵�侀噷鑻ユ�诲亸宸拰鐜矝鏂瑰悜鐩稿弽锛岃繖涓�鏉�
                       *   浼氳**缃� 0**锛堢 6.2 姝ョ殑鏂瑰悜涓�鑷存�ч挸浣嶏紝2026-10-14 鍔狅級
                       *   鈥斺�� 閭ｆ椂瀹冧笉浠ｈ〃鏈抚鐩告満瀹炴祴锛屾槸"杩欎竴甯т笉鎵撹繖涓柟鍚�"銆� */

int16 deviation_bias; /* 本帧原始偏置：NORMAL / CROSS为0，环岛按各阶段取值。
                       * 控制侧相减得到D项偏差；切换当帧不滤波并对齐D项历史。 */
int8 dev_clamp_dir;   /* 鏈抚 rise / in 鐨勬柟鍚戦挸浣嶏紙绗� 6.2 姝ワ級钀藉湪鍝釜鐜矝鏂瑰悜锛�
                       *   +1 = 鍙崇幆宀涳紙鏈抚涓嶈寰�宸︽墦锛夛紱-1 = 宸︾幆宀涳紙涓嶈寰�鍙虫墦锛夛紱
                       *    0 = 鏈抚娌￠挸浣嶏紙姝ｅ父鎯呭喌锛夈��
                       *
                       * 鈽� 涓轰粈涔堥渶瑕佸畠锛氱 6.2 姝ユ妸鍙嶅悜鐨勬�诲亸宸疆 0 涔嬪悗锛孭 椤圭‘瀹�
                       *   涓嶆墦浜嗭紝浣� **D 椤逛細鑷繁椤朵竴璁板弽鐨�** 鈥斺�� 缃� 0 璁�
                       *   dev_pure = 0 鈭� deviation_bias 鍙樻垚涓�涓父閲忥紝鑰屼笂涓�甯х殑
                       *   dev_pure 杩樺甫鐫�鐩告満鍋忕Щ锛宬d 涓�寰垎姝ｅソ缁欏嚭涓�涓�**鍜岀幆宀涙柟鍚�
                       *   鐩稿弽**鐨勬墦鑸碉紙杩涢挸浣嶉偅涓�甯э紝瑙� control.c 閲岀敤瀹冪殑鍦版柟锛夈��
                       *   鎵�浠ラ挸浣嶉偅涓�甯ф妸鏂瑰悜璁板湪杩欓噷锛屾帶鍒朵晶鎹鎶婂弽鍚戣緭鍑烘尅鎺夈��
                       * 鈽� 鍙湪**閽充綅閭ｄ竴甯�**闈� 0锛涙病閽充綅鐨勫抚鏄� 0锛堜笉闄愬埗锛夈��
                       * 鈽� CPU0 鍐呴儴閲忥細鍐欏湪绗� 6 姝ワ紙trackline锛孋PU0锛夛紝璇诲湪
                       *   diff_turn_get_diff()锛坈pu0_main 鈫� control锛屼篃鏄� CPU0锛夛紝
                       *   涓嶈法鏍革紝涓嶇敤 volatile銆� */



/* 鐜矝鍋忕疆鐨� 7 涓湰浣擄紙澹版槑鍜�"鍝潯绠″摢浜涚姸鎬�"閮藉湪 track.h 鐨�"鐜矝鍋忕疆"涓�鑺傦紱
 * 鑿滃崟鐨� ring 瀛愰〉鐩存帴鏀瑰畠浠級銆傚乏鍙崇幆宀涘叡鐢ㄤ竴濂楋紝姝ｈ礋鍙峰啓鍦ㄤ笅闈㈢ 6 姝ョ殑 switch 閲屻��
 *
 * 鈽� 杩欓噷**涓嶅啓鍒濆��**锛氶粯璁ゅ�硷紙28 / 9 / 9 / 28 / 15 / 0锛夊湪 menu.h 鐨�
 *   MENU_RING_*_DEFAULT锛屼笂鐢电敱 menu_init() 濉繘鏉� 鈥斺�� 鍏� menu_load_defaults()
 *   鍐欓粯璁ゅ�硷紝鍐� menu_flash_load() 鐢� DFLASH 閲屽瓨杩囩殑鍊艰鐩栥�俶enu_init() 鎺掑湪
 *   涓诲惊鐜箣鍓嶏紙瑙� cpu0_main.c锛夛紝trackline() 鍙彲鑳藉湪涓诲惊鐜噷璺戯紝鎵�浠ヨ繖 6 涓�
 *   鍙橀噺鍦ㄨ璇诲埌涔嬪墠涓�瀹氭槸濉ソ鐨勶紱鐪熷嚭鎰忓瀹冧滑涔熷彧鏄� 0锛堜笉鍔犲亸缃紝涓嶄細鎶婅溅甯﹂锛夈��
 *   鈽� 鍒湪杩欓噷琛ュ垵鍊� 鈥斺�� 鍜� menu.h 閭ｇ粍瀹忓啓鍚屼竴缁勬暟锛岃繜鏃╂敼浜嗕竴杈瑰繕浜嗗彟涓�杈广�� */
float ring_bias_detect;
float ring_bias_rise;
float ring_bias_in;
float ring_bias_found;
float ring_bias_inif;
/* inlost 鈥斺�� L_in 涓斿惊宸︾嚎妯″紡銆�**鏈抚鍙堟病鎵惧埌宸﹁竟鐣�**鏃堕澶栧啀宸﹀亸鐨勯偅涓�鏉�
 * 锛�2026-09-27 鍔狅紝鑿滃崟閲屽彨 inlost锛夈��
 * 瀹冩槸 inif 鐨�**杩藉姞閲�**銆佷笉鏄浛鎹細寰乏绾挎ā寮忎笅宸﹁竟鐣屾槸鏈抚鍞竴鍙俊鐨勪緷鎹紝
 * 瀹冧竴涓紝涓嚎灏遍��鍖栨垚琛ョ嚎鎺ㄧ畻鍑烘潵鐨勫亣涓嚎锛堢敋鑷虫病鏈変腑绾裤�佸亸宸洿鎺ュ洖 0锛夛紝
 * 杞︿細寰潃閭ｆ潯鍋囩嚎鏉ュ洖鎽� 鈥斺�� 杩欐椂鍐嶅線涓嬪帇涓�鐐广�佺瓑宸﹁竟鐣屽洖鏉ャ��
 * 鈽� 榛樿 0锛坢enu.h 鐨� MENU_RING_INLOST_DEFAULT锛夛細涓嶈皟瀹冩椂閫愬抚琛屼负鍜屽姞瀹冧箣鍓�
 *   涓�瀛椾笉宸紝宸﹁竟鐣屼涪涓嶄涪缁欑殑閮芥槸 -inif銆傝绗� 6 姝� LEFT_INSIDE 閭ｄ竴鏀�� */
float ring_bias_inlost;
/* riselst 鈥斺�� ENTRY_LEFT_RISE锛圠-RING锛変笖**鏈抚娌℃壘鍒板乏杈圭晫**鏃堕澶栧啀宸﹀亸鐨勯偅涓�鏉�
 * 锛�2026-10-05 鍔狅紝鑿滃崟閲屽彨 riselst锛夈��
 * 鍜� inlost 鍚屼竴涓�濊矾锛堝乏杈圭晫涓簡鍏堝線閲屽帇涓�鐐广�佺瓑瀹冨洖鏉ワ級锛屽彧鏄寕鍦�
 * **鍏ュ彛鍥炲崌**杩欎竴闃舵锛氳繖涓�闃舵鏈潵灏�"浠ュ乏杈圭晫涓哄敮涓�渚濇嵁"锛堢 4 姝ヨ蛋
 * SEARCH_MODE_LEFT锛屽彸杈圭晫鐢辫ˉ绾挎寜閫愯鏍囧畾瀹藉害鎺ㄧ畻锛夛紝宸﹁竟鐣屼竴涓紝涓嚎灏辨垚浜�
 * 琛ョ嚎鎺ㄥ嚭鏉ョ殑鍋囦腑绾裤�佺敋鑷虫暣娈垫病鏈変腑绾匡紙鍋忓樊鍥� 0锛夛紝杞︿細鏈濆綋鍓嶆湞鍚戠洿鍐层��
 * 鈽� 榛樿 0锛坢enu.h 鐨� MENU_RING_RISELOST_DEFAULT锛夈��
 * 鈽� 閰嶅鐨勭姸鎬佹満鏀瑰姩锛堜笉鑳藉彧鍔犺繖涓�鏉★級锛欵NTRY_LEFT_RISE 涓㈠乏杈圭晫**涓嶅啀绔嬪埢
 *   閫�鍥� ENTRY_LEFT_DETECT** 鈥斺�� 鍘熸潵閭ｄ竴鏀細鎶� track_state 鏀规垚 DETECT锛�
 *   浜庢槸绗� 6 姝ヨ鍒扮殑鏄� DETECT銆佸姞鐨勬槸 +detect 鐨�**鍙冲亸**锛岃繖涓�鏉℃案杩滆疆涓嶅埌銆�
 *   鐜板湪涓㈢嚎鐣欏湪 RISE锛岀 6 姝ユ墠鑳借鍒� "RISE + !left_ok" 骞跺噺杩欎竴鏉★紱
 *   宸﹁竟鐣屼竴鐩翠笉鍥炴潵杩樻湁 state_frame_cnt > 210 鐨勮秴鏃跺厹搴曪紙鍥� NORMAL锛夈��
 *   瑙佺 3 姝� ENTRY_LEFT_RISE 鍜岀 6 姝ュ悓涓�鐘舵�侀偅涓ゆ敮銆� */
float ring_bias_riselost;

/* 鍋忓樊鏃堕棿婊ゆ尝鐨勭郴鏁帮紙鑿滃崟 normal 瀛愰〉鐨� devfilt锛夆�斺�� **涓婁竴甯у崰鐨勬瘮閲�**锛屽崟浣� %銆�
 * 璁� w = 瀹� / 100锛岄�愬抚绠楃殑灏辨槸锛�
 *     deviation = w 脳 涓婁竴甯э紙婊ゆ尝鍚庣殑锛� + (1 - w) 脳 鏈抚瑁稿��
 * 榛樿 70 鍗� 0.7 脳 last + 0.3 脳 current 鈥斺�� 鎶婂崟甯ф姈鍔紙杈圭晫鐐硅烦涓�琛屻�佽ˉ绾垮湪
 * 涓嚎闄勮繎鏉ュ洖鎸戯級鎸夋椂闂村钩鍧囨帀锛岃浆鍚戜笉鍐嶈窡鐫�鍣０鎶栥��
 *
 * 鈽� 鍙綔鐢ㄥ湪**闈炵幆宀涚姸鎬�**锛圢ORMAL / CROSS锛涘垽鎹槸 track_in_ring 涓� 0锛�
 *   瑙� trackline() 绗� 6.5 姝ワ級銆傜幆宀涢偅鍑犳潯鍋忕疆鍜岄偅濂� PD 閮芥槸鐜板満鏍囧嚭鏉ョ殑锛�
 *   缁欏亸宸姞婊炲悗绛変簬鎶婂畠浠噸鏂版爣涓�閬嶃��
 * 鈽� 0 = 涓嶆护娉紙鐩存帴鐢ㄨ８鍊硷級锛涗笂闄愬崱鍦� 95 **灏辨槸涓嶈瀹冨埌 100** 鈥斺�� 100 鏃舵湰甯�
 *   鏉冨�间负 0锛屽亸宸細姘歌繙鍋滃湪"绗竴甯�"閭ｄ釜鏁颁笂锛岃溅鎸夊浐瀹氭湞鍚戠洿鍐层��
 * 鈽� 瀹冨拰鐜矝鍋忕疆鏄袱鍥炰簨锛氶偅涓�鏉℃槸"寰�鍝竟澶氳蛋鍑犲儚绱�"锛堝箙鍊硷紝宸叉姌杩� deviation锛夛紝
 *   杩欎竴鏉″彧鏀� deviation 鑷繁鐨勬椂闂村搷搴旓紝涓嶅姩鏂瑰悜銆�
 * 鈽� 鍒濆�煎悓鐜矝鍋忕疆锛氳繖閲�**涓嶅啓**锛屼笂鐢电敱 menu_init() 鐢� menu.h 鐨�
 *   MENU_DEV_FILTER_LAST_DEFAULT 濉紙鍏堝啓榛樿鍊笺�佸啀鐢� DFLASH 閲屽瓨杩囩殑鍊艰鐩栵級銆�
 *   鍒湪杩欓噷琛ヤ竴浠介粯璁ゅ�� 鈥斺�� 涓ゅ鍐欏悓涓�涓暟灏辨槸涓嬩竴涓�"鏀逛簡涓�杈瑰繕浜嗗彟涓�杈�"銆�
 *   鐪熷嚭鎰忓娌¤濉埌锛屽畠涔熷彧鏄� 0 = 涓嶆护娉紙瑁稿亸宸級锛屼笉浼氭妸杞﹀甫椋烇紱鑰屼笖
 *   menu_init() 鎺掑湪涓诲惊鐜箣鍓嶃�乼rackline() 鍙彲鑳藉湪涓诲惊鐜噷璺戯紝涓嶅瓨鍦�
 *   "杩樻病鍒濆鍖栧氨琚"鐨勭獥鍙ｃ�� */
float dev_filter_last_pct;

/* 鍏ョ幆瀹藉害鍒ゆ嵁鐨勯棬闄愶紙鍍忕礌锛岃彍鍗� ring 瀛愰〉鐨� gap锛夆�斺�� 瑙� track.h 鐨�"鍏ョ幆瀹藉害鍒ゆ嵁"
 * 涓�鑺傦細ENTRY_LEFT_DETECT 閲岄噺鍒扮殑璧峰琛屽弻杈归棿璺濆皬浜庡畠鎵嶆斁琛岃繘
 * ENTRY_LEFT_RISE 寰乏绾裤��
 *
 * 鈽� 绫诲瀷鏄� float锛屽拰鐜矝鍋忕疆 / devfilt 涓�鏍凤細鑿滃崟琛紙menu.c 鐨� menu_items[]锛�
 *   缁熶竴鐢� float* 鎸囪繃鏉ワ紝鏀瑰�笺�侀檺骞呫�佹樉绀洪兘涓嶇敤鍐嶅仛绫诲瀷杞崲锛涜繘鍒ゆ嵁鏃舵寜鏁存暟
 *   鍍忕礌姣旓紙鑿滃崟姝ラ暱鏄� 1銆佽寖鍥翠篃鏄暣鏁帮紝鎵�浠ュ�间竴瀹氭槸鏁存暟锛屾瘮杈冩椂涓嶄細涓㈢簿搴︼級銆�
 * 鈽� 鍒濆�煎悓鏍�**涓嶅啓**锛氫笂鐢电敱 menu_init() 鐢� menu.h 鐨�
 *   MENU_RING_ENTRY_GAP_DEFAULT 濉�佸啀琚� DFLASH 閲屽瓨杩囩殑鍊艰鐩栥��
 *   鐪熷嚭鎰忓娌¤濉埌锛屽畠涔熷彧鏄� 0 鈥斺�� 閭ｆ槸"姘歌繙杩涗笉浜嗙幆"锛堝垽鎹亽涓嶆垚绔嬶級锛�
 *   杞︿細鍦� DETECT 绛夋弧瓒呮椂閫�鍥� NORMAL锛屼笉浼氭妸杞﹀甫椋炪�� */
float ring_entry_gap_max;

/* 璧峰琛岋紙绂昏溅鏈�杩戦偅琛岋紝SEARCH_START_ROW = 103锛夌殑瀹炴椂鍙岃竟闂磋窛锛堝儚绱狅級銆�
 * 姣忓抚鍦� trackline() 绗� 2 姝ャ�佽ˉ绾夸箣鍓嶉噸绠楋紙瑙� start_row_gap()锛夛紱
 * -1 = 璇ヨ鍙栦笉鍒板弻杈广�侰ROSS 涓嬬 2 姝ヤ笉璺戯紝閭ｄ竴鏀噷鐩存帴缃� -1锛�
 * 涓嶇暀涓婁竴甯ч潪 CROSS 鐨勬棫鍊笺�� */
vint16 start_row_width = -1;
/* 鏈抚鏄笉鏄幆宀涚姸鎬侊紙1 = 鏄級銆�
 * 娑堣垂鏂圭幇鍦ㄦ湁涓ゅ锛歞iff-turn锛堟寫 PD 绯绘暟鍜岄檺骞咃級锛屼互鍙� cpu0_main.c 鐨勫熀閫� 鈥斺��
 * 1 灏辩洿鎺ュ彇鐜矝涓撳睘鍩洪�� rspd锛�2026-10-01 鍔犲洖鏉ワ紝瑙� menu.h 鐨� ring 瀛愰〉閭ｄ竴娈碉級銆�
 * 鈽� 2026-09-27 ~ 09-30 閭ｄ竴鐗堢‘瀹炲彇娑堣繃瀹�"閫夊熀閫�"鐨勭敤閫旓紙閭ｆ椂鍩洪�熷彧鐪� dev_thr锛夛紝
 *   杩欓噷鐨勮�佹敞閲婂洜姝ゅ啓鐫�"鍙栨秷浜�"锛況spd 鍔犲洖鏉ヤ箣鍚庡畠鍙堟垚浜嗗熀閫熺殑鍒ゆ嵁涔嬩竴锛屽埆鍐嶇収
 *   鑰佹敞閲婁互涓烘病浜虹敤銆傜幆宀涘涓ゆ潯鍩洪�熶箣闂存�庝箞鍒囪 cpu0_main.c锛�2026-10-11 璧风‖鍒囨崲锛夈��
 * 鈽� 姣忓抚鍦� trackline() 绗� 6 姝ラ偅涓�"鎸夌姸鎬佺粰鍋忕疆"鐨� switch 閲屽畾 鈥斺�� 閭ｄ釜 switch
 *   鏈潵灏遍�愭潯鍒椾妇鐜矝鐘舵�侊紝"鍝簺鐘舵�佺畻鐜矝"鍥犳鍙湁閭ｄ竴澶勫垪琛紙瑙� track.h锛夈��
 * 鈽� 鍒濆�� 0锛氱涓�甯� trackline() 涔嬪墠杞﹁繕娌″姩锛屼絾杩欎竴浣嶅繀椤绘湁纭畾鐨勫�硷紝
 *   涓嶈兘璁� diff-turn 鍦ㄧ涓�甯ч殢鏈烘寫涓�濂楃郴鏁般�傛斁琛岋紙track_reset锛夋椂涔熸竻 0銆� */
uint8 track_in_ring = 0;
uint8 binary_img[MT9V03X_H][MT9V03X_W];

volatile TrackState_t track_state = TRACK_STATE_NORMAL;

/* 鏍搁棿鍗忚瀵勫瓨鍣ㄦ湰浣擄紙绫诲瀷 / 瀛楁鍚箟 / 鍙戝竷椤哄簭瑙� track.h 鐨�"鍙屾牳鍒嗗伐涓�
 * 鏍搁棿鍗忚"涓�鑺傦級銆傗槄 杩欓噷**鏁呮剰涓嶅姞 #pragma section**锛氳瀹冨拰 cpu_init_finish
 * 涓�鏍疯惤鍦� .bss 鈫� dsram1锛屼袱涓牳閮界敤绾挎�у湴鍧�璁块棶锛屾槸宸茶璇佹槑鍙法鏍哥殑鍚屼竴绫诲唴瀛樸��
 * 锛堟湰宸ョ▼娌℃湁 .zbss/.zdata锛屾墍浠ヤ笉瀛樺湪"涓や釜鏍稿悇鑷妸 a0 绐楀彛瑙ｆ瀽鎴愯嚜宸辩殑 DSPR"
 * 閭ｄ釜闅愭偅銆傦級 */
ipc_t ipc;

/* ================================================================
 *  鐜矝鐘舵�佹満鍐呴儴鍙橀噺
 * ================================================================ */
static uint16 state_frame_cnt = 0;       // 褰撳墠鐘舵�佹寔缁抚鏁�
static uint8  conf_cnt = 0;              // 缃俊搴︾疮鍔犲櫒锛�0-255锛�
static int16  ref_right_pos = 0;         // 鍙傝�冨彸杈圭晫浣嶇疆锛堟甯稿惊杩规椂鎸佺画鏇存柊锛�
static int16  ref_left_pos = 0;          // 鍙傝�冨乏杈圭晫浣嶇疆

/* 閫愯杈圭晫鏌ユ壘琛� */
static int16 left_line[MT9V03X_H];
static int16 right_line[MT9V03X_H];
uint8 right_lost_flag = 0;
uint8 left_lost_flag = 0;
/* 鎷愮偣妫�娴嬬粨鏋滐紙姣忓抚鐢� detect_corner_by_edge() 鍒锋柊锛� */
static vuint8 left_fold_flag  = 0;        // 宸﹁竟鐣岀幆宀涙嫄鐐癸紙杩戠绗竴璞￠檺銆佽繙绔涓夎薄闄愶級
static vuint8 right_fold_flag = 0;        // 鍙宠竟鐣岀幆宀涙嫄鐐癸紙杩戠绗簩璞￠檺銆佽繙绔鍥涜薄闄愶級
static vuint8 left_cross_flag = 0;        // 宸︿晶妫�娴嬪埌鍗佸瓧鎷愮偣
static vuint8 right_cross_flag = 0;        // 鍙充晶妫�娴嬪埌鍗佸瓧鎷愮偣
/* 銆屾湰甯ф嫄鐐瑰垽鍒颁簡鍗佸瓧銆嶁�斺�� detect_corner_by_edge() 鎶� left/right_cross_flag 褰掑苟鎴�
 * 鐨勭粨璁轰綅锛孨ORMAL 鍒嗘敮闈犲畠鍐冲畾杩涗笉杩� CROSS锛堣绗� 3 姝ラ偅涓� if锛夈��
 *
 * 鈽� 2026-09-29 浠� cross_flag 鏀瑰悕鑰屾潵銆傚師鏉ュ畠鍜� search.c 鐨勫叏灞� cross_flag **鍚屽悕**锛�
 *   search.h 閲岄偅涓槸 `extern uint8 cross_flag`锛岃涔夋槸"杩欎竴瓒熷凡缁忚繘杩囪矾鍙ｄ簡"锛�
 *   鍙湪 cross_follow()锛圕ROSS 鐘舵�侀噷锛夌疆浣嶏紱鑰屾湰鏂囦欢杩欎釜鏄� static锛岄伄钄戒簡瀹冦��
 *   缁撴灉灏辨槸 鈥斺�� 杩欐浠ｇ爜鑳借姝ｇ‘璇诲埌**瀹屽叏渚濊禆閭ｄ釜閬斀**锛�
 *   NORMAL 鍒嗘敮閲� search.c 鐨� cross_flag 鎭掍负 0锛岀湡瑕佽鐨勬槸瀹冿紝杞﹀氨姘歌繙杩涗笉浜嗗崄瀛椼��
 *   鎵�浠ュ崈涓囧埆"椤烘墜"鍘绘帀 static 鎴栧垹鎺夊叾涓竴涓細鍘绘帀 static 浼氬彉鎴愮湡鐨勯噸澶嶅畾涔�
 *   锛堥摼鎺ユ湡鎶ラ敊锛夛紝鍒犳帀杩欎釜鍒欎細璁╄繘鍗佸瓧鐨勫垽鎹敼璇婚偅涓亽 0 鐨勫叏灞�锛堥潤榛樺け鏁堬級銆�
 *   鎷嗘垚涓や釜鍚嶅瓧涔嬪悗锛屼袱杈圭殑璇箟鍚勫綊鍚勭殑锛屼笉鍐嶄簰鐩搁伄钄姐��
 * 鈽� search.c 閭ｄ袱涓爣蹇椾綅瑕佹竻璇疯皟 cross_reset_flags()锛屽埆鍦ㄨ繖閲岀洿鎺ヨ祴鍊笺�� */
static vuint8 cross_corner_flag = 0;
static vint16 left_corner_row  = 0;
static vint16 left_corner_col  = 0;
static vint16 right_corner_row = 0;
static vint16 right_corner_col = 0;

/* phase1锛圕PU1锛夐噺鍒扮殑璧峰琛屽弬鑰冭竟鐣屼綅缃紝渚� CPU0 鐨� NORMAL 鍒嗘敮鏇存柊 ref_*_pos銆�
 * 鍘熸潵瀹冧滑鏄� trackline() 鐨勫眬閮ㄥ彉閲忥紱鎷嗗垎涔嬪悗涓や釜 half 涓嶅啀鍏变韩灞�閮ㄥ彉閲忥紝
 * 鎵�浠ユ嫀鍒版枃浠剁骇銆侰ROSS 涓� phase1 涓嶈窇锛屽畠淇╃敱 phase1 閭ｄ竴鏀樉寮忕疆 -1銆� */
static vint16 curr_left  = 0;
static vint16 curr_right = 0;
/* 鍒氬嚭鍗佸瓧鐨勯噸鍏ラ攣瀛橈紙甯э級锛氬嚭 CROSS 閭ｄ竴鍒荤疆涓婏紝涔嬪悗姣忓抚鍑� 1锛堝湪 trackline()
 * 绗� 3 姝� switch 涔嬪墠锛屼笉鎸戠姸鎬侊級锛岄潪 0 鏈熼棿 NORMAL 涓嶈繘 CROSS銆�
 * 涓轰粈涔堝繀椤绘湁瀹冭 track.h 鐨� CROSS_REENTRY_LOCK_FRAMES銆� */
static uint16 cross_reentry_lock = 0;
/* DETECT 鍏ュ満闈欓粯鏈熺殑鍓╀綑甯ф暟锛堣 track.h 鐨� RING_DETECT_HOLD_FRAMES锛夈��
 * 鍙湁涓ゅ鍔ㄥ畠锛氳繘 ENTRY_*_DETECT 鏃惰涓� RING_DETECT_HOLD_FRAMES锛堢 3 姝�
 * NORMAL 鍒嗘敮閭ｄ袱澶勶級锛屼箣鍚庢瘡甯у湪 trackline() 寮�澶村噺 1 鈥斺�� **閭ｄ竴鍙ユ晠鎰忔帓鍦�
 * phase1 涔嬪墠**锛歱hase1 璺戝湪 CPU1 涓婏紝瀹冪殑琛ョ嚎涔熻璇绘湰甯х殑杩欎釜鍊笺��
 * 0 = 涓嶅湪闈欓粯鏈熴�傗槄 璺ㄧ姸鎬佺暀涓嬬殑娈嬪�兼棤瀹筹細鍒ゆ嵁杩樿鐪� track_state
 * 锛堣 track_in_detect_hold()锛夛紝鑰屾瘡娆¤繘 DETECT 閮戒細閲嶆柊瑁呬笂銆� */
static uint8 ring_detect_hold_cnt = 0;
/* 保留原有稳态devfilt滤波记忆；NORMAL / CROSS切换当帧直接用新值重置。 */
static int16 dev_filter_out = 0;
static uint8 dev_filter_have = 0;

vuint8 left_follow_mode = 0;       // 寰乏绾挎ā寮忔爣蹇楋紙LEFT_INSIDE 鍐呮娴嬪埌鍙宠竟鐣屾嫄鐐瑰悗缃綅锛�
/* 鐜矝琛ョ嚎鍜屽崟杈逛腑绾垮叡鐢� track_width_for_row() 鐨勬爣瀹氬搴︺�� */
vuint8 left_ok;
vuint8 right_ok;
/* ================================================================
 *  杈呭姪鍑芥暟
 * ================================================================ */

/* ================================================================
 *  鎷愮偣妫�娴�
 *
 *  鍏ㄥ伐绋嬪敮涓�鐨勬嫄鐐规娴嬪嚱鏁版槸 detect_corner_by_edge()锛屽畾涔夊湪鏈枃浠朵笅鏂广��
 *  瀹冨湪鍥惧儚涓嬪崐鍖烘部杈圭晫婊戝姩绐楀彛锛屾牴鎹獥鍙ｅ唴涓ゆ鍚戦噺鎵�鍦ㄨ薄闄�
 *  鍖哄垎鐜矝鎷愮偣鍜屽崄瀛楁嫄鐐广��
 * ================================================================ */
/* ================================================================
 *  鎷愮偣妫�娴嬪伐鍏峰嚱鏁�
 * ================================================================ */

/*
 * quadrant_of 鈥� 鍚戦噺鎵�鍦ㄨ薄闄愶紙鍏ㄥ伐绋嬪敮涓�鐨勮薄闄愬垽鎹級
 *
 *   x 杞村悜鍙筹紙col 澧炲ぇ锛夛紝y 杞村悜涓婏紙row 鍑忓皬锛夛紝鍥犳锛�
 *     dx = 缁堢偣.col - 璧风偣.col
 *     dy = 璧风偣.row - 缁堢偣.row
 *   杩斿洖 1~4 琛ㄧず绗竴鑷崇鍥涜薄闄愶紱钀藉湪鍧愭爣杞翠笂锛坉x==0 鎴� dy==0锛夋椂杩斿洖 0锛�
 *   绔栫洿/姘村钩鐨勫悜閲忎笉鍚乏鍙充俊鎭紝涓嶅弬涓庢嫄鐐瑰垽鏂��
 */
static uint8 quadrant_of(int16 dx, int16 dy)
{
    if (dx > 0 && dy > 0) return 1;
    if (dx < 0 && dy > 0) return 2;
    if (dx < 0 && dy < 0) return 3;
    if (dx > 0 && dy < 0) return 4;
    return 0;
}

/*
 * edge_vector_quadrant 鈥� 杩斿洖杈圭晫鏁扮粍涓婁袱涓笅鏍囨瀯鎴愮殑鍚戦噺鎵�鍦ㄨ薄闄�
 *
 *   L_edge / R_edge 鐨勫厓绱犲竷灞�鐩稿悓锛坮ow, col, flag锛夛紝鏁呯敤鍏冪礌澶у皬
 *   鍜屾垚鍛樺亸绉荤粺涓�璇诲彇涓ょ杈圭晫鐐广��
 */
static uint8 edge_vector_quadrant(const void *edge, uint16 elem_size,
                                  uint16 start_index, uint16 end_index)
{
    const char *start = (const char *)edge + (uint32)start_index * elem_size;
    const char *end   = (const char *)edge + (uint32)end_index * elem_size;
    int16 start_row = *(const int16 *)start;
    int16 start_col = *(const int16 *)(start + sizeof(int16));
    int16 end_row   = *(const int16 *)end;
    int16 end_col   = *(const int16 *)(end + sizeof(int16));

    return quadrant_of(end_col - start_col, start_row - end_row);
}

/* 琛ョ嚎鐐逛笌鐪熷疄鎼滅嚎鐐圭殑杩炴帴澶勫彲鑳藉瓨鍦ㄨ烦璺冿紝涓嶈兘鎶婅繖绉嶆暟缁勬柇鐐瑰綋鎴愭嫄鐐广�� */
static uint8 edge_window_is_continuous(const void *edge, uint16 elem_size,
                                       uint16 start_index, uint16 end_index)
{
    uint16 i;
    int16 prev_row;
    int16 prev_col;

    /* flag=2 鏄� NORMAL 閫愯鎼滅储鐨勫崰浣嶈竟鐣岋紝鍙敤浜庤ˉ绾裤�佸亸宸拰鏄剧ず銆� */
    if (*((const uint8 *)edge + (uint32)start_index * elem_size
          + sizeof(int16) * 2) != 1)
        return 0;

    prev_row = *(const int16 *)((const char *)edge
               + (uint32)start_index * elem_size);
    prev_col = *(const int16 *)((const char *)edge
               + (uint32)start_index * elem_size + sizeof(int16));

    for (i = start_index + 1; i <= end_index; i++)
    {
        const char *point = (const char *)edge + (uint32)i * elem_size;
        int16 row = *(const int16 *)point;
        int16 col = *(const int16 *)(point + sizeof(int16));
        int16 row_delta = row - prev_row;
        int16 col_delta = col - prev_col;

        if (*(const uint8 *)(point + sizeof(int16) * 2) != 1)
            return 0;

        if (row_delta < 0) row_delta = -row_delta;
        if (col_delta < 0) col_delta = -col_delta;
        if (row_delta > 1 || col_delta > 1)
            return 0;

        prev_row = row;
        prev_col = col;
    }

    return 1;
}

static uint8 real_edge_count(const void *edge, uint16 elem_size, uint8 edge_count)
{
    uint16 i;
    uint8 count = 0;

    for (i = 0; i < edge_count; i++)
    {
        const uint8 *point = (const uint8 *)edge + (uint32)i * elem_size;
        if (*(point + sizeof(int16) * 2) == 1)
            count++;
    }
    return count;
}

/*
 * edge_row_quadrant 鈥� 鐢ㄩ�愯鏌ユ壘琛ㄦ眰"鍙︿竴鏉¤竟鐣�"鍦ㄦ寚瀹氳鍖洪棿涓婄殑鍚戦噺璞￠檺
 *
 *   near_row 鏄潬杩戣溅浣擄紙琛屽彿杈冨ぇ锛夌殑涓�绔紝far_row 鏄繙绔��
 *   left_line[] / right_line[] 鐢� build_row_arrays() 寤哄ソ锛屼袱娆¤皟鐢�
 *   detect_corner_by_edge() 涔嬪墠閮藉垰鍒锋柊杩囷紝鍙互鐩存帴褰�"鍙︿竴渚ц竟鐣屽湪
 *   鏌愪竴琛屼笂鐨勫垪鍧愭爣"鏉ユ煡銆�
 *
 *   浠绘剰涓�绔彇涓嶅埌杈圭晫鐐癸紙-1锛夋椂杩斿洖 0锛�0 涓庝换浣曠湡瀹炶薄闄愰兘涓嶇浉绛夛紝
 *   璋冪敤鏂瑰洜姝や笉浼氫綔搴熸嫄鐐光�斺�斿彟涓�渚т涪绾挎椂瀹佸彲鏀捐锛屼篃涓嶈兘鎶婃嫄鐐硅鏉�銆�
 */
static uint8 edge_row_quadrant(const int16 *line, int16 near_row, int16 far_row)
{
    int16 near_col;
    int16 far_col;

    if (near_row < 0 || near_row >= MT9V03X_H) return 0;
    if (far_row  < 0 || far_row  >= MT9V03X_H) return 0;

    near_col = line[near_row];
    far_col  = line[far_row];
    if (near_col == -1 || far_col == -1) return 0;

    return quadrant_of(far_col - near_col, near_row - far_row);
}

/*
 * detect_edge_corner 鈥� 宸﹀彸鍏辩敤鍚屼竴鍒ゆ嵁锛宻ide_right 鍙喅瀹氶暅鍍忚薄闄愩��
 * 杩斿洖 1 涓虹幆宀涘洖鎶橈紝2 涓哄崄瀛楋紝0 涓烘病鏈夋嫄鐐广��
 */
static uint8 detect_edge_corner(const void *edge, uint16 elem_size, uint8 count,
                                const int16 *other_rows, uint8 side_right,
                                int16 *corner_row, int16 *corner_col)
{
    uint16 scale;
    uint16 step;
    uint16 start_index;
    uint16 middle_index;
    uint16 end_index;
    uint8 near_expected = side_right ? 2 : 1;
    uint8 fold_expected = side_right ? 4 : 3;
    uint8 cross_expected = side_right ? 1 : 2;
    uint8 cross_found = 0;
    uint16 cross_index = 0;
    int16 cross_row = 0;
    int16 cross_col = 0;

    /*
     * 鐭獥鍙ｅ彲鑳藉彧鐪嬪埌鐜矝閽╁ご鐨勪笂琛屾锛屾殏瀛樺崄瀛楀�欓�夊苟缁х画鎵惧洖鎶樸��
     * 闀跨獥鍙ｈˉ瓒宠浆鍚戣瘉鎹紱鍙湁鐪熷疄杩炵画杈圭晫鍏佽鍙備笌锛岃ˉ绾挎帴缂濅笉鍙備笌銆�
     */
    for (scale = 1; scale <= 4; scale++)
    {
        step = CORNER_VECTOR_STEP * scale;
        for (start_index = 0; start_index + step * 2 < count; start_index++)
        {
            const char *start;
            const char *middle;
            const char *end;
            int16 start_row;
            int16 middle_row;
            int16 end_row;
            uint8 near_quadrant;
            uint8 far_quadrant;

            middle_index = start_index + step;
            end_index = middle_index + step;
            start = (const char *)edge + (uint32)start_index * elem_size;
            middle = (const char *)edge + (uint32)middle_index * elem_size;
            end = (const char *)edge + (uint32)end_index * elem_size;
            middle_row = *(const int16 *)middle;

            if (middle_row < IMAGE_H / 2)
                continue;
            near_quadrant = edge_vector_quadrant(edge, elem_size,
                                                 start_index, middle_index);
            far_quadrant = edge_vector_quadrant(edge, elem_size,
                                                middle_index, end_index);
            if (near_quadrant != near_expected ||
                (far_quadrant != fold_expected && far_quadrant != cross_expected))
                continue;
            if (edge_row_quadrant(other_rows, middle_row,
                                 *(const int16 *)end) == far_quadrant)
                continue;
            /* 鍏堢瓫閫夎薄闄愶紝鍙湁鍊欓�夌獥鍙ｆ墠閫愮偣妫�鏌ョ湡瀹炶竟鐣岃繛缁�с�� */
            if (!edge_window_is_continuous(edge, elem_size, start_index, end_index))
                continue;

            start_row = *(const int16 *)start;
            end_row = *(const int16 *)end;
            if (far_quadrant == fold_expected)
            {
                /* 鍥炴姌鍓嶅悗鍚勮嚦灏戜袱琛岋紝鎺掗櫎鏁存暟婊ゆ尝鎴栧崟琛屾姈鍔ㄩ�犳垚鐨勫亣鎶樿繑銆� */
                if (start_row - middle_row < 2 || end_row - middle_row < 2)
                    continue;
                /*
                 * 鍙厑璁稿悓涓�閽╁ご鐨勯暱绐楀彛瑕嗙洊鍗佸瓧鍊欓�夈��
                 * 杩滃鍙︿竴涓洖鎶樹笉鑳藉悶鎺夐潬杩戣溅浣撳凡妫�娴嬪埌鐨勭湡瀹炲崄瀛椼��
                 */
                if (cross_found &&
                    (middle_index > cross_index + CORNER_VECTOR_STEP * 2 ||
                     cross_index > middle_index + CORNER_VECTOR_STEP * 2))
                    continue;
                *corner_row = middle_row;
                *corner_col = *(const int16 *)(middle + sizeof(int16));
                return 1;
            }

            /* 鐪熷崄瀛椾繚鐣欏師鐭獥鍙ｅ垽鎹紱闀跨獥鍙ｅ彧鐢ㄤ簬纭鐜矝鍥炴姌銆� */
            if (scale == 1 && !cross_found)
            {
                cross_found = 1;
                cross_index = middle_index;
                cross_row = middle_row;
                cross_col = *(const int16 *)(middle + sizeof(int16));
            }
        }
    }

    if (cross_found)
    {
        *corner_row = cross_row;
        *corner_col = cross_col;
        return 2;
    }
    return 0;
}

/*
 * detect_corner_by_edge 鈥� 鐢ㄧ湡瀹炶竟鐣屾娴嬫嫄鐐广��
 * 宸︾幆宀� Q1 -> Q3锛屽彸鐜矝闀滃儚涓� Q2 -> Q4锛涘崄瀛楀垎鍒负 Q1 -> Q2銆丵2 -> Q1銆�
 * 澶氬昂搴︿紭鍏堢‘璁ゆ湁瀹為檯琛屽悜鍙嶈浆鐨勭幆宀涘洖鎶橈紝娌℃湁鍥炴姌璇佹嵁鎵嶉噰鐢ㄥ崄瀛楀�欓�夈��
 * 涓よ竟鍚屽悜寮洸鐨勭獥鍙ｄ綔搴燂紝鍗犱綅鐐逛笌鏁扮粍鏂偣涓嶅弬涓庡垽瀹氥��
 */
void detect_corner_by_edge(void)
{
    uint16 i;
    uint8 corner_type;
    int16 corner_row;
    int16 corner_col;
    int16 real_left_by_row[MT9V03X_H];
    int16 real_right_by_row[MT9V03X_H];
    uint8 left_real_count = real_edge_count(L_edge, sizeof(LEFT_EDGE), L_edge_count);
    uint8 right_real_count = real_edge_count(R_edge, sizeof(RIGHT_EDGE), R_edge_count);
    /* 涓� is_edge_valid 涓�鑷达紱杩欓噷涓嶈兘璇诲彇 phase1 灏氭湭鏇存柊鐨勪笂涓�甯� left_ok/right_ok銆� */
    uint8 left_current_ok = (uint8)(left_findflag && left_real_count >= 15);
    uint8 right_current_ok = (uint8)(right_findflag && right_real_count >= 15);

    /* 鏄剧ず鏌ユ壘琛ㄤ繚鐣欏崰浣嶇嚎锛涘嚑浣曞垽鎹彧鏌ョ湡瀹炲叓閭诲煙杈圭晫銆� */
    for (i = 0; i < MT9V03X_H; i++)
    {
        real_left_by_row[i] = -1;
        real_right_by_row[i] = -1;
    }
    for (i = 0; i < L_edge_count; i++)
    {
        if (L_edge[i].flag == 1 && L_edge[i].row >= 0 && L_edge[i].row < MT9V03X_H)
            real_left_by_row[L_edge[i].row] = L_edge[i].col;
    }
    for (i = 0; i < R_edge_count; i++)
    {
        if (R_edge[i].flag == 1 && R_edge[i].row >= 0 && R_edge[i].row < MT9V03X_H)
            real_right_by_row[R_edge[i].row] = R_edge[i].col;
    }

    left_fold_flag = 0;
    right_fold_flag = 0;
    left_cross_flag = 0;
    right_cross_flag = 0;
    cross_corner_flag = 0;

    if (left_real_count >= CORNER_VECTOR_MIN_PTS)
    {
        corner_type = detect_edge_corner(L_edge, sizeof(LEFT_EDGE), L_edge_count,
                                          real_right_by_row, 0, &corner_row, &corner_col);
        if (corner_type != 0)
        {
            left_fold_flag = (uint8)(corner_type == 1);
            left_cross_flag = (uint8)(corner_type == 2);
            left_corner_row = corner_row;
            left_corner_col = corner_col;
        }
    }

    if (right_real_count >= CORNER_VECTOR_MIN_PTS)
    {
        corner_type = detect_edge_corner(R_edge, sizeof(RIGHT_EDGE), R_edge_count,
                                          real_left_by_row, 1, &corner_row, &corner_col);
        if (corner_type != 0)
        {
            right_fold_flag = (uint8)(corner_type == 1);
            right_cross_flag = (uint8)(corner_type == 2);
            right_corner_row = corner_row;
            right_corner_col = corner_col;
        }
    }

    /* 寤剁敤鍙岃竟鍗佸瓧 / 鍗曡竟鍗佸瓧涓斿彟涓�渚ф棤鏁堢殑瑙勫垯锛岃竟鐣屾湁鏁堟�у彇褰撳墠甯с�� */
    if (
            (left_cross_flag && right_cross_flag)   ||
            (left_cross_flag && !right_current_ok)  ||
            (right_cross_flag && !left_current_ok)  ||
            (left_cross_flag && right_fold_flag)    ||
            (right_cross_flag && left_fold_flag)
       )
    {
        cross_corner_flag = 1;
    }
}

/* 鍦ㄤ袱娈靛悜閲忕殑鍏叡鐐瑰缁樺埗 5x5 鑹插潡锛氱幆宀涚豢鑹诧紝鍗佸瓧鍝佺孩鑹层�� */
static void draw_corner_marker(int16 row, int16 col, uint16 color)
{
    int16 center_x = (int16)((int32)col * (CAMERA_WIDTH / 2) / CAMERA_WIDTH);
    int16 center_y = (int16)((int32)row * (CAMERA_HEIGHT / 2) / CAMERA_HEIGHT);
    int8 dx;
    int8 dy;

    for (dy = -2; dy <= 2; dy++)
    {
        for (dx = -2; dx <= 2; dx++)
        {
            int16 x = center_x + dx;
            int16 y = center_y + dy;
            if (x >= 0 && x < (int16)tft180_width_max &&
                y >= 0 && y < (int16)tft180_height_max)
                tft180_draw_point((uint16)x, (uint16)y, color);
        }
    }
}

static void draw_detected_corners(void)
{
    if(left_cross_flag == 1)
    {
        draw_corner_marker(left_corner_row, left_corner_col,RGB565_MAGENTA);
    }
    if(left_fold_flag == 1)
    {
        draw_corner_marker(left_corner_row, left_corner_col,RGB565_GREEN);
    }
    if(right_cross_flag == 1)
    {
        draw_corner_marker(right_corner_row, right_corner_col, RGB565_MAGENTA);
    }

    if(right_fold_flag == 1)
    {
        draw_corner_marker(right_corner_row, right_corner_col, RGB565_GREEN);
    }
}

/*
 * build_row_arrays 鈥� 灏� L_edge[] / R_edge[] 灞曞钩涓洪�愯鏌ユ壘琛�
 * left_line[row] / right_line[row] 璁板綍璇ヨ鐨勮竟鐣屽垪鍧愭爣锛�-1 琛ㄧず鏃犳暟鎹�
 */
static void build_row_arrays(void)
{
    uint16 row;
    uint8 i;

    for (row = 0; row < MT9V03X_H; row++)
    {
        left_line[row]  = -1;
        right_line[row] = -1;
    }

    for (i = 0; i < L_edge_count; i++)
    {
        if (L_edge[i].flag && L_edge[i].row >= 0 && L_edge[i].row < MT9V03X_H)
            left_line[L_edge[i].row] = L_edge[i].col;
    }
    for (i = 0; i < R_edge_count; i++)
    {
        if (R_edge[i].flag && R_edge[i].row >= 0 && R_edge[i].row < MT9V03X_H)
            right_line[R_edge[i].row] = R_edge[i].col;
    }
}

/*
 * is_edge_valid 鈥� 鍒ゆ柇鏌愪晶杈圭晫鏄惁鏈夋晥
 * 鏉′欢锛氳捣濮嬬偣鎵惧埌 + 杈圭晫鐐规暟 鈮� 15锛堜繚璇佽繛缁�э級
 */
static uint8 is_edge_valid(uint8 findflag, uint8 edge_count)
{
    return (findflag && edge_count >= 15);
}

/*
 * get_ref_bound_pos 鈥� 鑾峰彇鏈�闈犺繎杞︿綋锛堝浘鍍忔渶搴曢儴锛夌殑杈圭晫鍒楀潗鏍�
 * side: 0=宸﹁竟鐣�, 1=鍙宠竟鐣�
 */
static int16 get_ref_bound_pos(uint8 side)
{
    int16 row;
    for (row = MT9V03X_H - 1; row >= 0; row--)
    {
        if (side == 0 && left_line[row] != -1)
            return left_line[row];
        if (side == 1 && right_line[row] != -1)
            return right_line[row];
    }
    return -1;
}

/*
 * start_row_gap 鈥� 璧峰琛岄檮杩戝乏鍙宠竟鐣岀殑瀹炴椂闂磋窛锛堝儚绱狅紱-1 = 鍙栦笉鍒板弻杈癸級
 *
 *   璧峰琛屽氨鏄� find_start_point() 鍘绘壘璧风偣鐨勯偅涓�琛岋紙SEARCH_START_ROW = 103锛�
 *   涔熸槸鎼滅储鐨勮捣鐐硅 L_start_y锛夛紝绂昏溅鏈�杩� 鈥斺�� 杩欎竴甯︾殑鍙岃竟闂磋窛鐩存帴鍙嶆槧
 *   "杞﹀ご搴曚笅杩欐璧涢亾鏈夊瀹�"锛屽叆鐜垽鎹紙ring_entry_gap_max锛夎鐨勫氨鏄繖涓��
 *
 *   鈽� 浠� SEARCH_START_ROW 寰�涓婃壘鏈�杩戠殑涓�琛�"鍙岃竟閮藉湪"鐨勶紝鏈�澶氭壘
 *     RING_ENTRY_GAP_ROW_SPAN(4) 琛岋紙鐞嗙敱瑙� track.h 閭ｄ釜瀹忕殑璇存槑锛�
 *     filter_lines() 鐨勬粦鍔ㄥ钩鍧囦細鎶婃渶涓嬮潰閭ｄ釜鐐圭殑琛屽彿浠� 103 鎷栧埌 102锛�
 *     103 琛屼笂姘歌繙娌℃湁鐐癸級銆傚線涓婃壘鐨勮鏁板繀椤荤暀涓婇檺 鈥斺�� 瓒婂線楂樿蛋閫忚瓒婄獎銆�
 *
 *   鈽� 蹇呴』鍦� fill_missing_bound() **涔嬪墠**璋冪敤銆傝ˉ绾夸細鎶婄己澶辩殑閭ｄ竴渚ф寜閫愯
 *     鏍囧畾瀹藉害鎺ㄥ嚭鏉ワ紙鑰屼笖琛ュ嚭鏉ョ殑鐐逛篃 append 杩� L_edge/R_edge锛夛紝琛ュ畬涔嬪悗
 *     閲忓埌鐨勫氨鏄爣瀹氬搴︼紝涓嶈兘鍐嶇敤浜庡叆鐜垽鎹�俤etect_corner_by_edge()
 *     鎺掑湪鍚屼竴浣嶇疆涔熸槸杩欎釜閬撶悊 鈥斺�� 杩欎袱涓嚱鏁伴兘鍙"鐪熷疄鎵埌鐨�"杈圭晫銆�
 *
 *   璇ヨ寖鍥村唴浠讳竴渚ч兘娌℃湁鐪熷疄杈圭晫鐐� 鈫� 杩斿洖 -1锛岃皟鐢ㄦ柟鎹鏀惧純鏈鍒ゆ嵁銆�
 */
static int16 start_row_gap(void)
{
    int16 row;
    uint16 i;

    for (row = SEARCH_START_ROW;
         row >= SEARCH_START_ROW - RING_ENTRY_GAP_ROW_SPAN;
         row--)
    {
        int16 left_col = -1;
        int16 right_col = -1;

        for (i = 0; i < L_edge_count; i++)
        {
            if (L_edge[i].flag == 1 && L_edge[i].row == row)
                left_col = L_edge[i].col;
        }
        for (i = 0; i < R_edge_count; i++)
        {
            if (R_edge[i].flag == 1 && R_edge[i].row == row)
                right_col = R_edge[i].col;
        }
        if (left_col != -1 && right_col != -1)
            return (int16)(right_col - left_col);
    }

    return -1;
}

/*
 * 鐜矝瀹藉害锛歞etect / found 鐢ㄨ摑鐗欒竟鐣屾牱鏈缓绔嬬殑閫愯鏍囧畾琛紝rise / in 鐢ㄥ浐瀹氬崐瀹�
 * 75锛岄兘涓嶅湪鐜唴瀹炴椂浼拌銆傝ˉ绾垮拰涓嚎鍗曡竟鍥為��鍏辩敤 track_width_for_row()锛�
 * 鏅�氬惊杩癸紙NORMAL / CROSS锛夌敤鍥哄畾鍗婂 half_track_width銆�
 * 鈽� 鐜矝閲屾寜闃舵鍙栧搴︼紙2026-10-14锛夛細detect / found 鏌� ring_track_width 閫愯琛紝
 *   rise / in 鐢� RING_RISE_IN_HALF_WIDTH(75) 脳2 鈥斺�� 瑙� track_width_for_row() 鐨勫嚱鏁板ご銆�
 *
 * 鈽� start_row_gap() 鏄�**鍞竴**杩樻妸"瀹藉害"褰撳疄鏃堕噺鏉ョ湅鐨勫湴鏂癸紙鍏ョ幆鍒ゆ嵁锛夛紝
 *   瀹冮噺鐨勬槸璧峰琛岀殑鐪熷疄鍙岃竟闂磋窛锛屼笉鍙備笌琛ョ嚎锛屼篃涓嶆敼 half_track_width銆�
 */

/*
 * confidence_add 鈥� 缃俊搴︾疮鍔犲櫒锛堝甫琛板噺锛�
 * condition=1 鏃剁疮鍔狅紝=0 鏃惰“鍑忥紝瀹炵幇鎶楀櫔鐨�"杩炵画N甯ф弧瓒�"妫�娴�
 */
static void confidence_add(uint8 condition)
{
    if (condition)
    {
        if (conf_cnt < 200) conf_cnt++;
    }
    else
    {
        if (conf_cnt > 0) conf_cnt--;
    }
}

/*
 * reset_ring_state 鈥� 閲嶇疆鎵�鏈夌幆宀涚浉鍏冲唴閮ㄥ彉閲�
 */
static void reset_ring_state(void)
{
    conf_cnt = 0;
    state_frame_cnt = 0;
    left_follow_mode = 0;
    /* 鈽� left_lost_flag / right_lost_flag 涔熷湪杩欓噷娓咃紙2026-09-26 鍔狅級銆�
     * 瀹冧滑鍘熸潵鍙湪鍚勪釜杞崲鐐逛笂涓�鍙ヤ竴鍙ュ湴娓� 鈥斺�� 鑰�**鍙崇幆宀涘叆鍙�**锛圢ORMAL 閲岃繘
     * ENTRY_RIGHT_DETECT 閭ｄ竴鏀級涓�鍙ラ兘娌℃竻锛屽乏鐜矝鍏ュ彛涔熷彧娓呬簡 left_lost_flag銆�
     * 浜庢槸娈嬬暀鐨� right_lost_flag = 1 浼氬甫鍒颁笅涓�娆″彸鐜矝妫�娴嬶細ENTRY_RIGHT_DETECT
     * 绗� 5 甯т竴鐪嬪埌 right_ok 灏辩洿鎺ヨ烦 ENTRY_RIGHT_RISE锛堟潯浠堕噷灏辨湁 right_lost_flag锛夛紝
     * 鎶�"鍙宠竟鐣屾秷澶辫繃鍙堟仮澶�"杩欓亾璇佹嵁鏁翠釜璺宠繃銆�
     * 娈嬬暀鐨勬潵婧愭槸 track_reset()锛堝仠杞� + F5 鏀捐涓嶆竻杩欎袱涓級锛氬仠杞︽椂杞︽鍋滃湪
     * LEFT_INSIDE 涓� !right_ok 鐨勮瘽锛岄偅浣嶅垰濂芥妸 right_lost_flag 缃簡 1銆�
     * 鏀惰繘杩欓噷涔嬪悗锛屾瘡涓姸鎬佽浆鎹紙浠ュ強 track_reset()锛夐兘鐪熺殑绛変簬"鍒氫笂鐢�"銆�
     * 鍚勮浆鎹㈢偣涓婂師鏈夌殑鏄惧紡娓呴浂鍥犳涓嶅啀蹇呰锛屼絾鐣欑潃鏃犲锛屼笉鍔ㄥ畠浠�� */
    left_lost_flag  = 0;
    right_lost_flag = 0;
}

/* ================================================================
 *  track_reset 鈥� 鎶婂惊绾跨姸鎬佹満鎷夊洖 NORMAL锛堣 track.h锛�
 * ================================================================
 *  鍋滆溅锛堟枒椹嚎 / 鍑虹晫锛岃 stop.c锛夋湡闂� trackline() 鏁存涓嶈窇锛�
 *  track_state 灏�**鍐诲湪鍋滆溅閭ｄ竴鍒�**鐨勫�间笂銆傛斁琛屾椂涓嶆竻鐨勮瘽锛岃溅浼氬甫鐫�
 *  鍋滆溅鍓嶇殑鐘舵�佹帴鐫�璺戯細
 *    路 CROSS 鍙墿 cross_break_flag 涓�涓嚭鍙ｏ紙鍑鸿矾鍙ｆ墠鍥� NORMAL锛岃涓嬮潰
 *      TRACK_STATE_CROSS 鐨勬敞閲婏級锛屽喕鍦� CROSS 閲屾斁琛屽悗灏变竴鐩存槸 CROSS锛�
 *    路 鐜矝閭ｅ嚑涓姸鎬侊紙*_INSIDE / EXIT_*_FOUND 鈥︼級鍚屾牱鏄崟鍚戜笅琛岀殑锛�
 *      浠庡崐璺帴鐫�璧板彧浼氱畻閿欎腑绾裤�佽ˉ閿欑嚎銆�
 *
 *  鎵�浠ユ斁琛� = 鍥炲埌"鍒氫笂鐢�"閭ｄ竴鍒伙細track_state 鍥� NORMAL锛屽啀璋冧竴娆�
 *  reset_ring_state() 鎶婅法鐘舵�佺暀涓嬫潵鐨� conf_cnt / state_frame_cnt /
 *  left_follow_mode / left_lost_flag / right_lost_flag 涓�璧锋竻鎺夛紙鍜屾瘡娆＄姸鎬�
 *  鍒囨崲鏃跺仛鐨勬槸鍚屼竴浠朵簨锛宑onf_cnt 涓嶆竻鐨勮瘽鍥� NORMAL 鐨勭涓�甯у氨鍙兘鐩存帴婊¤冻
 *  鏌愪釜鐜矝闂ㄩ檺锛沴ost 閭ｄ袱涓爣蹇椾笉娓呯殑璇濆彸鐜矝鍏ュ彛浼氳烦杩�"鍙宠竟鐣屾秷澶辫繃"杩欓亾
 *  璇佹嵁锛岃 reset_ring_state()锛夈��
 *
 *  鍏朵綑鍐呴儴閲忎笉鐢ㄧ锛屽畠浠悇鑷湁鏇磋繎鐨勫埛鏂扮偣锛�
 *    路 ref_left_pos / ref_right_pos 鈥斺�� 鍦� NORMAL 鍒嗘敮閲屾瘡甯ц鐪熷疄杈圭晫鍒锋柊锛�
 *    路 鐜矝鍋忕疆 鈥斺�� 闈炵幆宀涚姸鎬佹亽涓� 0锛屼笅涓�甯� trackline() 绗� 6 姝ラ噸绠楀苟鎶樿繘
 *      deviation锛坉eviation_bias 閭ｄ竴浠戒篃璺熺潃琚噸绠楋紝涓嶇敤鍗曠嫭娓咃紝瑙佷笅锛夛紱
 *    路 cross_reentry_lock 鈥斺�� 杩欓噷涓�璧锋竻 0锛氭斁琛屽氨鏄�"鍒氫笂鐢�"锛屼笉璇ュ啀鍘嬬潃涓婁竴涓�
 *      鍗佸瓧鐣欎笅鏉ョ殑閲嶅叆閿佸瓨锛堣 track.h 鐨� CROSS_REENTRY_LOCK_FRAMES锛夈��
 *    路 dev_filter_have 鈥斺�� 鍋忓樊鏃堕棿婊ゆ尝鐨勮蹇嗘爣璁帮紙瑙佺 6.5 姝ワ級锛氭竻 0 =
 *      "娌℃湁涓婁竴甯�"锛屾斁琛屽悗鐨勭涓�甯х洿鎺ョ敤瑁稿�艰惤浣嶃�傚仠杞︽湡闂� trackline() 涓嶈窇锛�
 *      dev_filter_out 鍐诲湪鍋滆溅閭ｄ竴鍒绘垨鏇存棭锛堟枒椹嚎涔嬪墠銆佺敋鑷崇幆宀涗箣鍓嶏級鐨�
 *      鑰佸�间笂锛屼笉娓呯殑璇濇斁琛岀涓�甯т細鎷胯繖涓�佸�煎幓鍔犳潈锛岃浆鍚戞槸閿欑殑銆�
 *      鈽� 鍙竻 have銆佷笉娓� out锛歰ut 涓嬩竴甯у氨浼氳瑁稿�艰鐩栵紝娓呬笉娓呴兘涓�鏍枫��
 * ================================================================ */
void track_reset(void)
{
    track_state = TRACK_STATE_NORMAL;
    reset_ring_state();
    cross_reentry_lock = 0;
    dev_filter_have = 0;
    /* 鍥炴甯搁偅涓�濂� PD锛氭斁琛屼箣鍚庤溅鏄粠 NORMAL 閲嶆柊寮�濮嬬殑锛屼笉鑳藉甫鐫�鍋滆溅閭ｄ竴鍒�
     * 鐨勭幆宀涚姸鎬佺户缁敤鐜矝绯绘暟锛堣 track.h 鐨� track_in_ring锛夈�� */
    track_in_ring = 0;
}

/* ================================================================
 *  鐜矝璧涢亾鍏ㄥ鏍囧畾锛氭暟缁勪笅鏍� = 鍥惧儚琛屽彿 - 棣栬锛屽崟浣嶄负鍍忕礌銆�
 *
 *  ring_track_width锛�45~102锛夆�斺�� detect锛圗NTRY_*_DETECT锛夊拰 found
 *  锛圗XIT_*_FOUND锛変袱涓樁娈垫煡杩欏紶琛紙閫夎〃鍦� track_width_for_row()锛夈��
 *
 *  鈽� in_track_width锛�55~102锛�**褰撳墠娌℃湁浣跨敤鐐�**锛�2026-10-14 璧风殑鍙ｅ緞锛夛細
 *    rise / in 涓や釜闃舵鐨勮ˉ绾挎敼鍥炲浐瀹氬崐瀹� 75锛埫�2 = 150锛岃
 *    RING_RISE_IN_HALF_WIDTH锛夛紝涓嶅啀鏌ヨ繖寮犺〃銆傝〃鐣欑潃 鈥斺�� 浠ュ悗瑕佸啀鎶婇偅涓や釜
 *    闃舵鏀瑰洖閫愯鏍囧畾锛屾帴鍥炲幓灏辫锛堝弬鑰� track_width_for_row()锛夈��
 *
 *  ring 琛細鍚岃澶氱偣娌跨敤 build_row_arrays() 鐨勬渶鍚庝竴涓偣锛堝乏渚х 99 琛屽彇 36锛夈��
 *  鍙充晶绗� 45 琛屽彇杩炵画杈圭晫 116锛岃垗寮冩湯灏炬í鍚戣烦鍙樼偣 128銆�
 *  閲嶅鐨� (102,33)/(102,154) 涓嶅鍔犺鏁帮紱鏈噰鏍疯娌跨敤鏈�杩戠鐐广��
 * ================================================================ */
#define RING_WIDTH_FIRST_ROW  45
#define RING_WIDTH_LAST_ROW   102

static const uint8 ring_track_width[RING_WIDTH_LAST_ROW - RING_WIDTH_FIRST_ROW + 1] =
{
     49,  50,  51,  53,  53,  55,  57,  57,  59,  60,  /* 45..54 */
     61,  62,  64,  65,  66,  67,  69,  69,  71,  72,  /* 55..64 */
     73,  74,  76,  77,  79,  80,  81,  82,  84,  84,  /* 65..74 */
     86,  88,  88,  90,  91,  92,  94,  95,  96,  97,  /* 75..84 */
     99,  99, 101, 103, 104, 105, 106, 107, 109, 110,  /* 85..94 */
    111, 112, 114, 114, 116, 118, 119, 121              /* 95..102 */
};

/* rise / in 闃舵琛ョ嚎鐨勫浐瀹氬崐瀹斤紙2026-10-14锛�
 *
 * 琛ョ嚎锛坒ill_missing_bound锛夊拰涓嚎鍗曡竟鍥為��锛坒ill_imagedeal_row /
 * calculate_midline_deviation锛夊叡鐢ㄨ繖涓よ绠楀嚭鐨勫叏瀹� 鈥斺�� 杩欐槸鍏ㄥ伐绋嬪彇瀹藉害鐨�
 * 鍞竴涓�鍙ｏ紝鎵�浠ユ敼杩欎竴澶勶紝涓や釜娑堣垂鏂瑰悓姝ヨ窡涓娿��
 *
 * 杩欎袱涓樁娈电敤**鍥哄畾**鍗婂 75锛堝叏瀹� 2 脳 75 = 150锛夛紝鍜屽弬鑰冨伐绋�
 * 锛坰mart-car-main 鐨� TRACK_HALF_WIDTH = 75锛岃ˉ绾跨敤 脳2锛変互鍙� 2.0 鏀归�愯鏍囧畾琛�
 * 涔嬪墠鐨勬棫鍙ｅ緞涓�鑷淬��
 * 鈽� 涓嶅鐢� half_track_width锛�= TRACK_HALF_WIDTH锛屾湰宸ョ▼ 60锛夛細閭ｆ槸 NORMAL /
 *   CROSS 鐨勫崐瀹斤紱鐜唴 rise / in 鏍囧畾鐨勫氨鏄� 75锛屼袱涓暟鍚勭鍚勭殑锛屽埆鍚堝苟銆� */
#define RING_RISE_IN_HALF_WIDTH  75

#define in_WIDTH_FIRST_ROW 55
#define in_WIDTH_LAST_ROW  102

static const uint8 in_track_width[in_WIDTH_LAST_ROW - in_WIDTH_FIRST_ROW + 1] =
{
     91,  91,  89,  87,  86,  86,  85,  85,  85,  85,  /* 55..64 */
     86,  86,  86,  87,  88,  88,  89,  90,  91,  92,  /* 65..74 */
     93,  94,  95,  96,  97,  98,  99,  99, 101, 102,  /* 75..84 */
    103, 104, 106, 106, 107, 108, 110, 111, 111, 113,  /* 85..94 */
    114, 114, 116, 117, 119, 119, 120, 121             /* 95..102 */
};

/* ================================================================
 *  track_in_detect_hold 鈥� 鏈抚鏄笉鏄湪 DETECT 鐨勫叆鍦洪潤榛樻湡閲�
 * ================================================================
 *  銆岃繘 DETECT 鐨勫ご RING_DETECT_HOLD_FRAMES 甯ф寜 NORMAL 寰嚎銆嶈繖浠朵簨鐨�**鍞竴**
 *  鍒ゆ嵁锛堜负浠�涔堣瀹冭 track.h 閭ｄ釜瀹忔梺杈癸級銆傞潤榛樻湡閲� DETECT 瀵�**寰嚎閭ｅ嚑鏉¤矾**
 *  涓�寰嬪綋 NORMAL 鐢紝鎵�浠ュ嚒鏄鍖哄垎 NORMAL / DETECT 鐨勫湴鏂归兘鏉ラ棶杩欎竴鍙ワ細
 *    路 鏈枃浠讹細track_width_for_row()锛堝搴﹁〃锛夈�乫ill_missing_bound()锛堣ˉ涓嶈ˉ锛夈��
 *      trackline() 绗� 4 姝ワ紙寰嚎妯″紡锛夈�佺 6 姝ワ紙鍋忕疆 + track_in_ring锛夛紱
 *    路 search.c锛歴earch_neighborhood() 鍜� dev_from_midline() 閲岄偅涓ゆ潯
 *      **NORMAL 涓撳睘**鐨勫垎鏀紙璧风偣涓㈣竟閲嶆壘銆佹仮澶嶇嚎绉荤獥锛夈��
 *  鈽� 鐘舵�佹満鑷繁涓嶆嬁瀹冨綋"鐘舵�佹槸涓嶆槸 NORMAL"鐢細闈欓粯鏈熼噷 track_state 灏辨槸
 *    ENTRY_*_DETECT锛堝睆骞曚笂涔熻鏄剧ず L_DET / R_DET锛夛紝鐘舵�佹満璇ヨ窇鐨勮繕鏄収璺� 鈥斺��
 *    鍙湁"鈫� RISE"閭ｄ竴鏉¤闈欓粯鏈熸尅浣忥紙瑙佺 3 姝ラ偅涓ゆ敮锛夛紝
 *    "鈫� CROSS"閭ｄ袱鏉�**鐓у父鐢熸晥**銆�
 *  鈽� 鍒ゆ嵁蹇呴』**鍚屾椂**鐪嬬姸鎬佸拰璁℃暟鍣細璁℃暟鍣ㄦ槸璺ㄧ姸鎬佺暀涓嬫潵鐨勶紙杩� CROSS 涔嬪悗杩樹細
 *    寰�涓嬪噺鍑犲抚锛夛紝鍗曠湅瀹冧細鎶� CROSS / NORMAL 涔熺畻鎴愰潤榛樻湡銆� */
uint8 track_in_detect_hold(void)
{
    return (uint8)((ring_detect_hold_cnt > 0) &&
                   (track_state == TRACK_STATE_ENTRY_LEFT_DETECT ||
                    track_state == TRACK_STATE_ENTRY_RIGHT_DETECT));
}

/* ================================================================
 *  track_width_for_row 鈥� 杩欎竴琛岃鐢ㄧ殑璧涢亾鍏ㄥ锛堣ˉ绾� / 涓嚎鍗曡竟鍥為��鍏辩敤锛�
 * ================================================================
 *  琛ョ嚎锛坒ill_missing_bound锛夊拰涓嚎鍗曡竟鍥為��锛坒ill_imagedeal_row /
 *  calculate_midline_deviation锛夐兘浠庤繖閲屽彇瀹藉害锛屾墍浠ラ�夎〃鍦ㄨ繖涓�澶勫畾姝汇��
 *
 *  NORMAL / CROSS 鈥斺�� 鍥哄畾鍏ㄥ 2 * half_track_width锛�
 *  鐜矝閲屾寜**闃舵**鍙栧搴︼紙2026-10-14锛夛細
 *      detect锛圗NTRY_*_DETECT锛�/ found锛圗XIT_*_FOUND锛夆啋 ring_track_width 閫愯琛紱
 *      rise  锛圗NTRY_*_RISE锛�  / in   锛�*_INSIDE锛�    鈫� 鍥哄畾鍗婂 75锛屽叏瀹�
 *          = 2 * RING_RISE_IN_HALF_WIDTH锛�150锛夈��
 *  鏈垪鍒扮殑鐜矝鎬侊紙姝ｅ父娴佺▼閲屼笉璇ュ嚭鐜帮級鎸� ring 琛ㄥ厹搴曘��
 * ================================================================ */
int16 track_width_for_row(int16 row)
{
    const uint8 *table;
    int16        first_row;
    int16        last_row;

    /* 璇诲綋鍓嶇姸鎬侊細track_in_ring 瑕佸埌鏈抚鍋忓樊璁＄畻涔嬪悗鎵嶆洿鏂般��
     * 鈽� track_in_detect_hold()锛欴ETECT 鐨勫叆鍦洪潤榛樻湡涔熸寜鏅�氬叏瀹斤紙閭ｅ嚑甯у氨鏄�
     *   鍦ㄦ寜 NORMAL 寰嚎锛岃 track.h 鐨� RING_DETECT_HOLD_FRAMES锛夆�斺�� 闈欓粯鏈熼噷
     *   detect 鐨勮ˉ绾挎湰鏉ュ氨涓嶈窇锛坒ill_missing_bound() 寮�澶存尅鎺変簡锛夛紝杩欎竴鏀墿涓�
     *   鍞竴鐨勬秷璐规柟鏄� search.c 閲�"鍗曡竟杈圭晫鎺ㄤ腑绾�"閭ｆ潯锛屽畠瑕佺殑姝ｆ槸 NORMAL 鐨勫搴︺�� */
    if (track_state == TRACK_STATE_NORMAL || track_state == TRACK_STATE_CROSS ||
        track_in_detect_hold())
        return (int16)(2 * half_track_width);

    switch (track_state)
    {
    case TRACK_STATE_ENTRY_LEFT_RISE:      /* rise锛氳繘鐜�斾腑锛岃创鐫�鍐呭湀 */
    case TRACK_STATE_ENTRY_RIGHT_RISE:
    case TRACK_STATE_LEFT_INSIDE:          /* in锛氱幆鍐� */
    case TRACK_STATE_RIGHT_INSIDE:
        /* 鍥哄畾鍗婂 75锛堝叏瀹� 150锛夛紝涓嶅啀閫愯鏌ヨ〃 鈥斺�� 瑙� RING_RISE_IN_HALF_WIDTH */
        return (int16)(2 * RING_RISE_IN_HALF_WIDTH);

    default:                               /* detect / found锛屼互鍙婂厹搴� */
        table     = ring_track_width;
        first_row = RING_WIDTH_FIRST_ROW;
        last_row  = RING_WIDTH_LAST_ROW;
        break;
    }

    if (row < first_row) row = first_row;
    if (row > last_row)  row = last_row;
    return (int16)table[row - first_row];
}

/* ================================================================
 *  琛ョ嚎绛栫暐 鈥� 鏍规嵁褰撳墠鐘舵�侀�夋嫨涓嶅悓鐨勮ˉ绾挎柟寮�
 * ================================================================
 *  瀹藉害涓�寰嬭蛋 track_width_for_row()锛坉etect / found 鏌� ring_track_width 閫愯琛ㄣ��
 *  rise / in 鐢ㄥ浐瀹氬崐瀹� 75脳2锛夛紝鎵�浠ユ湰鍑芥暟鍙礋璐�"寰�鍝竴渚цˉ銆佽ˉ鍝簺琛�"銆�
 *
 *  鈽� 2026-10-14锛�**鍑哄彛纭锛圗XIT_*_FOUND锛変篃琛ョ嚎浜�** 鈥斺�� 浠ュ墠杩欎袱鏀粈涔堥兘涓嶅仛
 *    锛�"淇濈暀宸︿晶鍘熷嚭鍙ｈ涓�"锛夈�傜幇鍦ㄦ寜寰嚎渚ф帹缂哄け鐨勯偅涓�渚э紝鍜� detect 鍚屼竴濂�
 *    锛堝搴�=鍚屼竴寮� ring_track_width 琛級銆傚摢涓�渚у彲闈犵敱 mode2 鍜屽亸缃竴璧峰畾锛�
 *      EXIT_LEFT_FOUND  鈫� 绗� 4 姝ヨ蛋 SEARCH_MODE_RIGHT銆佸亸缃� +found銆岀揣璺熷彸杈圭晫銆�
 *                         鈫� 鍙冲彲闈狅紝琛ュ乏杈圭晫锛堝拰 ENTRY_LEFT_DETECT 鍚岀粍锛夛紱
 *      EXIT_RIGHT_FOUND 鈫� SEARCH_MODE_LEFT銆佸亸缃� 鈭抐ound銆岀揣璺熷乏杈圭晫銆�
 *                         鈫� 宸﹀彲闈狅紝琛ュ彸杈圭晫锛堝拰 ENTRY_RIGHT_DETECT 鍚岀粍锛夈��
 *    琛ュ嚭鏉ョ殑鐐硅繘 L_edge[] / R_edge[]锛岀 4 姝ョ殑涓嚎鍥犳鐢�**鐪熻竟鐣� + 琛ュ嚭鐨�
 *    杈圭晫**鍙栦腑鐐圭畻鍑烘潵銆�
 *    鈽� 閫�鍑烘満鍒朵竴涓瓧娌″姩锛欵XIT_*_FOUND 鐨勫洖 NORMAL 鍒ゆ嵁鍙 left_ok / right_ok
 *      鍜屼袱涓� lost 鏍囧織锛堥兘鍦ㄧ 2 姝ャ�佽ˉ绾�**涔嬪墠**绠楀ソ锛夛紝琛ョ嚎鏀圭殑鏄偣琛紝涓嶆槸
 *      瀹冦�俿tate_frame_cnt / confidence 閭ｅ涔熶笉鍙楀奖鍝嶃��
 * ================================================================ */
static void fill_missing_bound(void)
{
    int16 row;
    /* 涓や晶浣跨敤鐩稿悓閫愯鍏ㄥ锛岀幆鍐呭惊绾块攣瀛樺鐢� left_follow_mode锛屾柟鍚戠敱鐘舵�佸尯鍒嗐�� */

    /* 鈽� DETECT 鐨勫叆鍦洪潤榛樻湡涓嶈ˉ绾匡紙閭ｅ嚑甯ф寜 NORMAL 寰嚎锛岃�� NORMAL 鏄笉琛ョ殑 鈥斺��
     *   瑙佷笅闈� NORMAL / CROSS 閭ｄ竴鏀殑璇存槑锛夈�備袱涓� detect 鐨� case 閮藉湪涓嬮潰閫愭潯
     *   鍒椾妇锛岃繖閲岀粺涓�鎸℃帀锛岀渷寰椾互鍚庡線 switch 閲屽姞鍒嗘敮鏃舵紡涓�澶勩�� */
    if (track_in_detect_hold())
        return;

    switch (track_state)
    {
    /* 宸﹀叆鍙� / 鍙崇幆宀涘惊鍙崇嚎 / 宸﹀嚭鍙ｏ細鍙宠竟鐣屽彲闈狅紝鎺ㄧ畻缂哄け宸﹁竟鐣屻�� */
    case TRACK_STATE_ENTRY_LEFT_DETECT:
    case TRACK_STATE_ENTRY_RIGHT_RISE:
    case TRACK_STATE_RIGHT_INSIDE:
    case TRACK_STATE_EXIT_LEFT_FOUND:
        if (track_state == TRACK_STATE_RIGHT_INSIDE && !left_follow_mode)
            break;
        for (row = MT9V03X_H - 1; row >= 0; row--)
        {
            if (left_line[row] == -1 && right_line[row] != -1)
            {
                left_line[row] = right_line[row] - track_width_for_row(row);
                if (left_line[row] < 0) left_line[row] = 0;
                if (L_edge_count < MAX_EDGE_POINTS)
                {
                    L_edge[L_edge_count].row  = row;
                    L_edge[L_edge_count].col  = left_line[row];
                    L_edge[L_edge_count].flag = 1;
                    L_edge_count++;
                }
            }
        }
        break;

    /* 鍙冲叆鍙� / 宸︾幆宀涘惊宸︾嚎 / 鍙冲嚭鍙ｏ細宸﹁竟鐣屽彲闈狅紝鎺ㄧ畻缂哄け鍙宠竟鐣屻�� */
    case TRACK_STATE_ENTRY_RIGHT_DETECT:
    case TRACK_STATE_ENTRY_LEFT_RISE:
    case TRACK_STATE_LEFT_INSIDE:
    case TRACK_STATE_EXIT_RIGHT_FOUND:
        if (track_state == TRACK_STATE_LEFT_INSIDE && !left_follow_mode)
            break;
        for (row = MT9V03X_H - 1; row >= 0; row--)
        {
            if (right_line[row] == -1 && left_line[row] != -1)
            {
                right_line[row] = left_line[row] + track_width_for_row(row);
                if (right_line[row] >= IMAGE_W) right_line[row] = IMAGE_W - 1;
                if (R_edge_count < MAX_EDGE_POINTS)
                {
                    R_edge[R_edge_count].row  = row;
                    R_edge[R_edge_count].col  = right_line[row];
                    R_edge[R_edge_count].flag = 1;
                    R_edge_count++;
                }
            }
        }
        break;

    /* 姝ｅ父鍜屽崄瀛椾笉琛ョ嚎锛圢ORMAL 鍙岃竟閮界湡鎵埌鎵嶅惊銆丆ROSS 璧版渶闀跨櫧鍒楅偅涓�濂楋級銆� */
    case TRACK_STATE_NORMAL:
    case TRACK_STATE_CROSS:
    default:
        break;
    }
}

/* ================================================================
 *  鐘舵�佸悕鑾峰彇锛堣皟璇�/鏄剧ず鐢級
 * ================================================================ */
const char* get_track_state_name(void)
{
    switch (track_state)
    {
    case TRACK_STATE_NORMAL:           return "NORL  ";
    case TRACK_STATE_ENTRY_LEFT_DETECT:return "L_DET ";
    case TRACK_STATE_ENTRY_RIGHT_DETECT:return "R_DET";
    case TRACK_STATE_ENTRY_LEFT_RISE:  return "L-RING";
    case TRACK_STATE_ENTRY_RIGHT_RISE: return "R-RING";
    case TRACK_STATE_CROSS:            return "CROSS ";
    case TRACK_STATE_LEFT_INSIDE:      return "L_in  ";
    case TRACK_STATE_RIGHT_INSIDE:     return "R_in  ";
    case TRACK_STATE_EXIT_RIGHT_FOUND: return "FOUND ";
    case TRACK_STATE_EXIT_LEFT_FOUND:  return "LFOUND";
    default:                           return "UN    ";
    }
}

/* state_in_ring() 宸插垹闄わ紙2026-09-20锛夛細鍋忓樊褰撳垵鏀逛负鍏ㄥ浘閫愯鍙栧钩鍧囧悗涓嶅啀鏈夊尯鍩燂紝
 * 鐘舵�佹満涓嶅啀闇�瑕佸線鍋忓樊渚т紶"鏈抚绠楃幆宀�"銆�
 * 锛堢姸鎬佹灇涓炬湰韬笉鍔紝鐜矝鐘舵�佹満銆佸樊閫熺殑 kp/kd 鍒嗘。閮借繕鍦ㄦ寜鐘舵�佽蛋銆傦級
 * 鈽� 2026-10-11 鍋忓樊鏀规垚"鍓嶇灮琛岋紙鑿滃崟 devrow锛夎捣鐨勪竴娈�"鍙栧钩鍧囥��2026-10-12 瀹氭垚
 *   "鍓嶇灮琛� 鈫� 寰嚎璧峰琛� + 涓夎鏉冮噸"锛堣 search.h锛夆�斺�� 杩欎竴娈典粛鐒�**涓庣姸鎬佹棤鍏�**锛�
 *   鎵�浠ヨ繖涓粨璁轰笉鍙橈細鐘舵�佹満鐓ф棫涓嶇敤寰�鍋忓樊渚т紶浠讳綍"鏈抚绠楃幆宀�"鐨勬爣蹇椼�� */

/* ================================================================
 *  trackline() 鈥� 涓诲鐞嗗嚱鏁�
 *
 *  姣忓抚璋冪敤涓�娆★紝瀹屾垚锛�
 *    1. 浜屽�煎寲
 *    1.5 鏂戦┈绾挎壂绾匡紙stop_scan()锛屽彧璇讳簩鍊煎浘锛夛細缁撴灉渚涙湰鍑芥暟绗� 3 姝ョ殑鍗佸瓧鎶戝埗锛�
 *        浠ュ強 cpu0_main.c 閲� stop_update() 鐨勫仠杞﹀姩浣滀娇鐢�
 *    2. 杈圭嚎瀵绘壘锛堟寜鏈抚鍏ュ彛鐘舵�佷簩閫変竴锛欳ROSS 浠�涔堥兘涓嶅仛 鈥斺�� 鍗佸瓧鎵嚎鍦ㄧ 4 姝�
 *       鐢� cross_follow() 涓�鎶婂仛瀹岋紱鍏朵綑璧板師鏈夌殑 璧风偣鎼滅储 + 鍏偦鍩� + 琛ョ嚎锛�
 *    3. 鐘舵�佹満杞崲锛堝熀浜庣疆淇″害绱姞 + 鍑犱綍楠岃瘉锛�
 *    4. 杈圭嚎瀵绘壘 + 璁＄畻涓嚎鍋忓樊锛堟寜鏈�缁堢姸鎬佷簩閫変竴锛屼笌绗� 2 姝ュ悓涓�濂楀垎鏀級
 *       CROSS 璧� cross_follow()锛堟渶闀跨櫧鍒楁壂绾挎硶锛夛紝鍏朵綑璧板叓閭诲煙 + 涓嚎鍋忓樊銆�
 *       闈� CROSS 鐨勫亸宸槸"鍓嶇灮琛岋紙鑿滃崟 normal 瀛愰〉鐨� devrow 鐜扮畻锛夆啋 寰嚎璧峰琛�"杩欎竴娈�
 *       閫愯銆屼腑绾� - 灞忓箷涓嚎銆嶆寜涓夎鏉冮噸鍔犳潈骞冲潎锛堝嘲鍦ㄦ涓紝闄ゆ暟鏄潈閲嶄箣鍜岋紝瑙� search.h锛夛紝
 *       涓庣姸鎬佹棤鍏炽��
 *    6. 鐜矝鍋忕疆 鈥斺�� **鐩存帴鎶樿繘 deviation**锛�2026-10-12 鏀瑰洖姝ｅ父寰抗锛岃绗� 6 姝�
 *       娉ㄩ噴锛夛紱涓嶅啀鍗曠嫭鍑轰竴涓彉閲忎氦缁欐帶鍒朵晶銆�
 *       鈽� 椤哄甫鎶婃姌杩涘幓鐨勮繖娈靛亸缃彟瀛樹竴浠藉埌 deviation_bias锛�2026-10-13锛夆�斺��
 *         鍙粰鎺у埗渚х殑 D 椤�"鍑忓洖鍘�"鐢紝瑙侀偅棰楀彉閲忋��
 *       鍚屾椂涔熸槸"鏈抚鍦ㄤ笉鍦ㄧ幆宀涗笂"锛坱rack_in_ring锛夊敮涓�琚畻鍑烘潵鐨勫湴鏂广��
 *    6.2 rise / in 闃舵鐨勬柟鍚戜竴鑷存�ч挸浣嶏紙2026-10-14 鍔狅級鈥斺�� ENTRY_*_RISE 鍜�
 *       *_INSIDE 閲岃嫢鎬诲亸宸拰鐜矝鏂瑰悜鐩稿弽锛堝彸鐜矝鍗村乏鍋� / 宸︾幆宀涘嵈鍙冲亸锛夛紝鏈抚
 *       deviation 鐩存帴缃� 0锛屼笉璁╃浉鏈烘姈鍔ㄦ妸杞︽湞鐜矝澶栦晶椤朵竴涓嬨�俤etect / found 涓嶉挸銆�
 *       瑙佺 6.2 姝ラ偅娈垫敞閲娿��
 *    6.5 鍋忓樊鏃堕棿婊ゆ尝 鈥斺�� 涓�闃朵綆閫氾紝**鍙护闈炵幆宀涚姸鎬�**锛圢ORMAL / CROSS锛夛紝
 *       绯绘暟鏄彍鍗� normal 瀛愰〉鐨� devfilt锛堣绗� 6.5 姝ラ偅娈垫敞閲婏級銆�
 *       鈽� 缂栧彿 6.5 涓嶆槸绗旇锛氬畠鐗╃悊涓婂氨鎺掑湪 6 鍜� 7 涔嬮棿锛堣璇荤 6 姝ュ垰绠楀ソ鐨�
 *         track_in_ring锛夈��
 *    7. 灞忓箷鏄剧ず锛圕ROSS 涓嬬敾鍗佸瓧鎵嚎鐨� 绾�/钃濆弻杈圭晫 + 涓ゆ潯鏈�闀跨櫧鍒� + 榛勪腑绾匡紝
 *       涓嶇敾鍏偦鍩熺殑杈圭嚎/鎷愮偣锛�
 *
 *  鈽� 涓婇潰杩欎唤缂栧彿鍜屼笅闈㈠悇姝ョ殑鏍囬**涓�鑷�**锛氬畠鍘熸潵鎶婄幆宀涘亸缃� / 灞忓箷鏄剧ず鍐欐垚
 *    绗� 5 / 6 姝ワ紝姝ｆ枃閲屽嵈鏄 6 / 7 姝ワ紙姝ｆ枃绗� 5 姝ョ殑浣嶇疆绌虹潃锛夛紝涓ゅ瀵逛笉涓� 鈥斺��
 *    2026-09-28 鎸夋鏂囨敼榻愩��
 *
 *  CROSS 鐘舵�佸叏绋嬩笉璺戞湰宸ョ▼鐨勫叓閭诲煙鎼滅嚎锛岃绗� 2銆�4 姝ョ殑鍒嗘敮銆�
 *
 *  鈽� 瀵规帶鍒朵晶鐨勬帴鍙ｏ細**鍙湁 deviation 涓�涓�** 鈥斺�� 鐜矝鍋忕疆宸茬粡鍦ㄧ 6 姝ユ姌杩涘幓浜�
 *    锛�2026-10-12 鏀瑰洖姝ｅ父寰抗锛夛紝diff_turn 鎷垮埌瀹冨氨鍜屾甯歌矾娈典竴鏍峰鐞嗭細
 *    P 璇昏８鍊笺�丏 寰护娉㈠�笺�佽嚜閫傚簲 kd 鐓х畻銆傛棫鐗�"绾亸宸� / 鍋忕疆鍒嗕袱涓弬鏁颁紶"
 *    鐨勫舰寮忔病鏈夋仮澶嶃��
 *    鈽� 鍞竴鐨勪緥澶栨槸 D 椤癸細绗� 6 姝ユ妸鎶樿繘鍘荤殑閭ｆ鍋忕疆鍙﹀瓨浜嗕竴浠藉埌 deviation_bias锛�
 *      diff_turn_get_diff() 鐢ㄥ畠鎶� D 椤硅鐨�**绾浉鏈哄亸宸�**杩樺師鍑烘潵锛�2026-10-13锛夆�斺��
 *      涔熷氨鏄亸缃繘 P銆佷笉杩� D銆傝閭ｉ鍙橀噺鑷繁鐨勬敞閲娿��
 * ================================================================ */
/* ================================================================
 *  鍙屾牳鍒嗗伐 鈥斺�� phase1 / phase2锛堣窇鍦� CPU1 涓婏級
 * ================================================================
 *  trackline() 鍘熸湰鏄竴鏉″崟甯т覆琛岄摼锛岀幇鍦ㄦ寜"鐘舵�佹満鍦ㄥ摢"鍔堟垚涓ゆ锛�
 *
 *      浜屽�煎寲 鈫� 绗竴閬嶆悳绾� 鈫� 鎷愮偣#1 鈫� 銆愮姸鎬佹満銆� 鈫� 绗簩閬嶆悳绾� 鈫� 鎷愮偣#2 鈫� 鈥�
 *               鈹斺攢鈹�鈹�鈹�鈹�鈹�鈹�鈹�鈹� phase1锛圕PU1锛夆攢鈹�鈹�鈹�鈹�鈹�鈹�鈹�鈹�鈹�   鈹斺攢 phase2锛圕PU1锛夆攢鈹�
 *
 *  绗簩閬嶆悳绾跨殑 search_mode 鏄�**鐘舵�佹満**锛圕PU0锛夊湪鏈抚閲屽畾涓嬫潵鐨勶紙瑙佷笅闈㈢ 4 姝�
 *  閭ｄ釜 switch锛夛紝鎵�浠ヨ繖鏉￠摼琚姸鎬佹満鍔堝紑锛屾瘡甯у繀椤讳竴闂竴绛斾袱娆� 鈥斺�� 杩欐槸鏈鎷嗗垎
 *  **鍞竴**鐨勭粨鏋勬�ф敼鍔紝涔熸槸骞惰搴︾殑涓婇檺鎵�鍦ㄣ��
 *
 *  鈽� 涓ら亶鎷愮偣鍚勫杺璋侊紝鎷嗗垎鍓嶅悗瀹屽叏涓�鏍凤細
 *      phase1 鐨勬嫄鐐圭粨鏋� 鈫� 鐘舵�佹満锛�
 *      phase2 鐨勬嫄鐐圭粨鏋� 鈫� 鍙杺灞忓箷锛坉raw_detected_corners()锛夈��
 *    锛堢姸鎬佹満璇荤殑涓�鐩存槸 phase1 閭ｄ竴閬嶏紱phase2 閭ｄ竴閬嶅彧涓哄睆骞曟爣娉ㄨ�岃窇 鈥斺��
 *      杩欎竴鐐逛粠 phase2 閲� detect_corner_by_edge() 涓婇潰閭ｅ彞鍘熸敞閲婂氨鑳界湅鍑烘潵銆傦級
 *
 *  鈽� 琛ョ嚎锛坒ill_missing_bound锛夊湪涓ゆ閲岄兘瑕佽窇涓�娆★紝鍜屾媶鍒嗕箣鍓嶄繚鎸佷竴鑷达細
 *    瀹冭 track_state / left_follow_mode锛圕PU0 鍐欙級锛屾墍浠ラ偅涓や釜鍙橀噺鏄�
 *    CPU0鈫扖PU1 鏂瑰悜鐨勮法鏍搁噺锛屽繀椤� volatile锛堣 track.h锛夈��
 *
 *  鈽呪槄 閾佸緥锛�**CPU1 渚т笉鏀句换浣曟樉绀轰唬鐮�** 鈥斺�� 鏈枃浠朵笅闈㈣繖涓や釜 phase 鍑芥暟銆佷互鍙�
 *     瀹冧滑璋冪敤鍒扮殑姣忎竴涓嚱鏁帮紝閮戒笉璁稿嚭鐜� tft180_* / draw_*锛堢敾鐐广�佺敾绾裤��
 *     鎺ㄥ浘銆佹竻灞忛兘绠楋級銆傚睆骞曠浉鍏崇殑浠ｇ爜鍏ㄩ儴鐣欏湪 CPU0锛氭湰鏂囦欢鐨勭 7 姝ユ樉绀哄潡
 *     锛坱rackline() 鏈熬閭ｆ tft180_show_gray_image + draw_edges /
 *      draw_detected_corners / draw_cross_lines / draw_center_line /
 *      draw_dev_row锛夈��
 *     search.c 閲岄偅鍑犱釜 draw_* 鐨勫疄鐜般�乻top.c 鐨� stop_draw_zebra()銆�
 *     menu.c 鏁翠釜鑿滃崟銆佷互鍙� cpu0_main.c 鐨勮鏁拌銆�
 *     鐞嗙敱锛氬睆骞曟槸 CPU0 鐨勫璁撅紙SPI2 + 閭ｅ嚑涓� GPIO 閮藉湪 CPU0 鐨勫垵濮嬪寲閲岄厤鐨勶級锛�
 *     鑰� phase 鍑芥暟鏄湪鏍搁棿鏈嶅姟寰幆閲岃 CPU1 鎵ц鐨� 鈥斺�� 鍦ㄨ繖涓や釜鍑芥暟閲屽姞涓�鍙�
 *     tft180_xxx() 灏辩瓑浜庤涓や釜鏍稿悓鏃跺幓椹卞姩鍚屼竴涓� SPI 澶栬銆�
 *     鎷愮偣鏍囨敞锛坉raw_detected_corners锛夎鐨勬槸 phase2 鐨勭粨鏋滐紝閭ｆ槸**鏁版嵁**璺ㄦ牳锛�
 *     鐢荤殑鍔ㄤ綔浠嶇劧鍙戠敓鍦� CPU0 鈥斺�� 鍒妸"璋佷骇鍑烘暟鎹�"鍜�"璋佺敾"娣蜂负涓�璋堛��
 * ================================================================ */

/* 绗竴閬嶏細浜屽�煎寲 + 璧风偣鎼滅储 + 鍏偦鍩� + 琛ョ嚎 + 鎷愮偣#1銆�
 * 鍏ㄩ儴璇彞閮芥槸浠庡師 trackline() 绗� 1銆�2 姝ラ�愬瓧鎼繃鏉ョ殑锛屼竴涓瓧娌℃敼
 * 锛堝彧鏈� CROSS 閭ｄ竴鏀殑灞�閮ㄥ彉閲� curr_left/curr_right 鐜板湪鏄枃浠剁骇 static锛夈�� */
static void track_frame_phase1(void)
{
    /* ---- 1. 浜屽�煎寲 ---- */
    binarize_image(mt9v03x_image, binary_img);
    image_use = binary_img;

    /* ---- 2. 杈圭嚎瀵绘壘锛堟寜鏈抚鍏ュ彛鐘舵�佷簩閫変竴锛� ----
     *  CROSS锛氳繖閲屼粈涔堥兘涓嶅仛锛堝崄瀛楁壂绾� cross_follow() 鍦ㄧ 4 姝ヤ竴鎶婂仛瀹岋級銆�
     *  鍏朵綑锛氳捣鐐规悳绱� + 鍏偦鍩� + 琛ョ嚎鏁存潯娴佹按绾匡紝涓�瀛椾笉鍔ㄣ�� */
    if (track_state == TRACK_STATE_CROSS)
    {
        /* CROSS 閲屼笉璺戝叓閭诲煙锛屾病鏈夊師鍥惧彛寰勭殑杈圭晫锛屽彇涓嶅埌鍙傝�冧綅缃��
         * curr_left / curr_right 鍙湪 NORMAL 鐨勫叆鍙ｅ垽瀹氶噷琚锛孋ROSS 涓嶈銆� */
        curr_left  = -1;
        curr_right = -1;
        /* 鍗佸瓧涓嬫病閲忓搴︼細缃� -1锛屽埆璁╁睆骞曪紙鍜屽叆鐜垽鎹級璇诲埌涓婁竴甯ч潪 CROSS 鐨勬棫鍊笺�� */
        start_row_width = -1;
    }
    else
    {
        search_mode = SEARCH_MODE_MIDDLE;
        find_start_point(image_use);
        search_neighborhood();
        build_row_arrays();
        detect_corner_by_edge();       /* 鍙鍙栬ˉ绾垮墠鐨勭湡瀹炶竟鐣岀偣 */

        /* 璧峰琛岀殑瀹炴椂鍙岃竟瀹藉害锛屽悓鏍峰彧璇昏ˉ绾垮墠鐨勭湡瀹炶竟鐣� 鈥斺�� 蹇呴』鎺掑湪
         * fill_missing_bound() 涔嬪墠锛堜箣鍚庨噺鐨勮瘽缂哄け鐨勪竴渚у凡琚寜鏍囧畾鍏ㄥ琛ヤ笂锛�
         * 閲忓埌鐨勬槸琛ョ嚎瀹藉害锛屼笉鑳界敤浜庡叆鐜垽鎹級銆� */
        start_row_width = start_row_gap();

        fill_missing_bound();

        left_ok  = is_edge_valid(left_findflag,
                                real_edge_count(L_edge, sizeof(LEFT_EDGE), L_edge_count));
        right_ok = is_edge_valid(right_findflag,
                                real_edge_count(R_edge, sizeof(RIGHT_EDGE), R_edge_count));

        curr_left  = get_ref_bound_pos(0);
        curr_right = get_ref_bound_pos(1);
    }
}

/* 绗簩閬嶏細鎸� CPU0 鐘舵�佹満閫夊畾鐨� search_mode 閲嶆柊鎼滅嚎 + 鎷愮偣#2銆�
 * 璋冪敤鍓� search_mode 蹇呴』宸茬粡鐢辫皟鐢ㄦ柟璁惧ソ锛圕PU0 璧� ipc_run(IPC_CMD_PHASE2, mode)锛�
 * CPU1 渚х敱 track_cpu1_service() 浠� ipc.req_mode 閲屽彇鍑烘潵璧嬬粰瀹冿級銆�
 * 璇彞鍚屾牱浠庡師 trackline() 绗� 4 姝ラ�愬瓧鎼繃鏉ャ�� */
static void track_frame_phase2(void)
{
    clear_find_point();
    find_start_point(image_use);
    search_neighborhood();
    build_row_arrays();

    /* 鏈�缁堟悳绱㈡ā寮忎笅鍏堟娴嬬湡瀹炶竟鐣岋紝渚涙湰甯у睆骞曟嫄鐐规爣娉ㄤ娇鐢� */
    detect_corner_by_edge();

    fill_missing_bound();
}

#if TRACK_CPU1_ENABLE
/* ================================================================
 *  鏍搁棿鎻℃墜 鈥斺�� CPU0 渚э細涓�闂竴绛旓紙涓ユ牸涔掍箵锛屾棤閿侊級
 * ================================================================
 *  鍙戝竷椤哄簭锛氬厛鍐欒浇鑽� 鈫� __dsync() 鈫� **鏈�鍚�**鍐欏簭鍙枫�傚簭鍙锋槸鍞竴鐨勪簨浠躲��
 *  ack_seq 鐢� == 姣斿鍗曡皟閫掑鐨勫彿锛岄噸澶嶇殑 / 杩囨湡鐨� ack 姘歌繙涓嶄細琚璁ゆ垚褰撳墠杩欐潯銆�
 *
 *  鈽� 涓轰粈涔堜笉鐢� IfxCpu_acquireMutex()锛氭湰鍗忚姣忎釜鍙橀噺鍦ㄤ换涓�鏃跺埢鍙湁涓�涓啓鑰咃紝
 *    鏈潵灏变笉闇�瑕侀攣銆傚姞閿佸弽鑰屽紩鍏ユ柊鏁呴殰妯″紡 鈥斺�� 鎸侀攣鏃� trap 浼氭妸瀵规柟姘镐箙姝婚攣銆�
 * ================================================================ */
static void ipc_run(uint8 cmd, uint8 mode)
{
    uint32 seq;

    ipc.req_cmd  = cmd;
    ipc.req_mode = mode;
    __dsync();                      /* 杞借嵎鍏堜簬搴忓彿鍙 */

    seq = ipc.req_seq + 1u;
    ipc.req_seq = seq;              /* 鍙戝竷 */

    /* 鈽� 鏃犳潯浠舵绛夛紙鎸夎姹備笉鍋氳秴鏃跺厹搴曪級銆傝繖閲屾案涔呭崱浣忓氨璇存槑 CPU1 宸茬粡 trap 姝绘帀锛�
     *   鐜板満闈犲睆骞曚笂鐨� ipc.cpu1_ticks 杩樺湪涓嶅湪鍙橈紝鍒嗚鲸"CPU1 鎱�"杩樻槸"CPU1 姝�"銆� */
    while (ipc.ack_seq != seq) { }

    __dsync();                      /* 缁撴灉鏅氫簬搴忓彿鍙 */
}
#endif
/* ================================================================
 *  鏍搁棿鎻℃墜 鈥斺�� CPU1 渚э細鏍搁棿鏈嶅姟寰幆
 * ================================================================
 *  鐢� core1_main() 璋冪敤锛屾甯告儏鍐典笉杩斿洖銆�
 *
 *  鈽� 涓�闂竴绛旀亽绛夊紡锛氭敹鍒板嚑鏉″懡浠ゅ氨鍥炲嚑娆� ack锛�**CROSS 甯т篃鐓у彂 PHASE2**
 *    锛堝甫 IPC_SEARCH_NONE 鍝ㄥ叺锛孋PU1 鏀跺埌鍚庝粈涔堥兘涓嶅仛銆佺洿鎺ュ簲绛旓級鈥斺��
 *    淇濇寔閰嶅钩姣旂渷涓�鏉℃秷鎭�奸挶锛氬畠璁�"杩欎竴甯ф湁娌℃湁琚潤榛樻紡鎺�"鍙樻垚灞忓箷涓�
 *    鍙互鐩存帴瀵圭収鐨勮鏁帮紙phase1_cnt / phase2_cnt锛夈��
 *  鈽� 鑷棆鏈熼棿鍙兘琚湰鏍哥殑涓柇鎵撴柇锛堟湰宸ョ▼閲� STM1 鏄矾鐢卞埌 CPU1 鐨勶級锛屾棤瀹筹細
 *    鍗忚閲屾病鏈変换浣�"蹇呴』涓嶅彲涓柇"鐨勪复鐣屽尯銆�
 *  鈽呪槄 杩欎釜寰幆锛堜互鍙婂畠璋冪敤鐨勪袱涓� phase锛夐噷**缁濆涓嶈鍑虹幇鏄剧ず浠ｇ爜** 鈥斺�� 瑙佷笂闈�
 *     "鍙屾牳鍒嗗伐 鈥斺�� phase1 / phase2" 閭ｆ寮�澶寸殑閾佸緥銆傚睆骞曟槸 CPU0 鐨勫璁俱��
 * ================================================================ */
void track_cpu1_service(void)
{
    uint32 served = 0;

    ipc.ack_seq    = 0;             /* 娓呮帀鍙兘瀛樺湪鐨勮繃鏈� ack锛屽埆璁╃涓�甯ц鍒� */
    ipc.phase1_cnt = 0;
    ipc.phase2_cnt = 0;
    ipc.err_seq    = 0;

    for (;;)
    {
        /* 绛夋柊鍛戒护銆俢pu1_ticks 鍐欑殑鏄湰鏍� DSPR锛屼笉璧� SRI锛屽嚑涔庨浂鎴愭湰銆� */
        while (ipc.req_seq == served)
            ipc.cpu1_ticks++;

        __dsync();                  /* acquire */

        if (ipc.req_seq != served + 1u)
            ipc.err_seq++;          /* 鍙璐︼紝涓嶆敼鍙樿涓� */

        if (ipc.req_cmd == IPC_CMD_PHASE1)
        {
            track_frame_phase1();
            ipc.phase1_cnt++;
        }
        else if (ipc.req_cmd == IPC_CMD_PHASE2)
        {
            if (ipc.req_mode != IPC_SEARCH_NONE)
            {
                search_mode = (SearchMode_t)ipc.req_mode;
                track_frame_phase2();
            }
            ipc.phase2_cnt++;
        }
        /* 鍏朵粬鍛戒护锛氫粈涔堥兘涓嶅仛锛屽彧涓轰繚鎸�"涓�闂竴绛�"閰嶅钩 */

        served++;
        ipc.ack_cmd = ipc.req_cmd;
        __dsync();                  /* 缁撴灉鍏堜簬搴忓彿鍙 */
        ipc.ack_seq = served;       /* 鍙戝竷 */
    }
}

int16 *track_raw_deviation(void)
{
    /* 渚涙帶鍒朵晶璇诲彇鏈抚婊ゆ尝鍓嶅亸宸紱瀛樺偍鐣欏湪鍑芥暟鍐咃紝淇濈暀鐜版湁鍏ㄥ眬鎺ュ彛銆� */
    static int16 raw_deviation = 0;
    return &raw_deviation;
}

void trackline(void)
{
    /* 鏈抚瑕佸姞鐨勭幆宀涘亸缃紙甯︾鍙凤紝鍋忓樊鍙ｅ緞鍍忕礌锛夈��
     * 鈽� float锛氱 6 姝ョ殑鍋忕疆婧愭槸閭� 8 涓� float 鍙橀噺锛堣彍鍗曢噷鐩存帴鏀圭殑灏辨槸瀹冧滑锛夛紝
     *   杩欓噷涓嶅仛 8 娆″彇鏁达紝鍙湪鏈�鍚庢姌杩� deviation锛坕nt16锛夋椂鍙栨暣涓�娆°�� */
    float bias_to_apply;
    TrackState_t state_at_frame_start = track_state;

    /* ---- 0. DETECT 鍏ュ満闈欓粯鏈熺殑鍊掕鏃讹紙瑙� track.h 鐨� RING_DETECT_HOLD_FRAMES锛�----
     * 鈽� 浣嶇疆璁茬┒锛氬繀椤绘帓鍦ㄤ笅闈㈢ 1 姝ワ紙phase1锛�**涔嬪墠** 鈥斺�� phase1 璺戝湪 CPU1 涓婏紝
     *   瀹冪殑琛ョ嚎瑕佽 track_in_detect_hold()锛屽拰绗� 3 姝ョ姸鎬佹満銆佺 4 / 6 姝ヨ鍒扮殑
     *   蹇呴』鏄悓涓�涓�硷紱鎺掑湪 state_frame_cnt++ 閭ｅ効锛堢 3 姝ワ級灏变細宸竴甯э紝
     *   闈欓粯鏈熺殑鏈�鍚庝竴甯т細鍑虹幇"CPU1 宸叉寜 NORMAL 琛ョ嚎銆丆PU0 宸叉寜 DETECT 閫夋ā寮�
     *   鍜屽亸缃�"杩欑鍗婃柊鍗婃棫鐨勫抚銆�
     * 鈽� 杩欓噷鍙�掑噺锛岃琛紙= RING_DETECT_HOLD_FRAMES锛夊湪绗� 3 姝� NORMAL 鍒嗘敮杩�
     *   DETECT 鐨勯偅涓ゅ銆� */
    if (ring_detect_hold_cnt)
        ring_detect_hold_cnt--;

    /* ---- 1. 鍥惧儚鍓嶇锛堜簩鍊煎寲 + 绗竴閬嶆悳绾� + 鎷愮偣#1锛夆�斺�� 璺戝湪 CPU1 ----
     * 鏈嚱鏁板師鏉ョ殑绗� 1銆�2 姝ユ暣娈垫惉鍒颁簡 CPU1 鐨� track_frame_phase1()锛堝嚱鏁颁綋瑙佹湰
     * 鏂囦欢涓婃柟锛夛紝杩欓噷鍙彂涓�鏉″懡浠ゃ�佺劧鍚庣瓑瀹冨仛瀹屻��
     *
     * 鈽� 杩欎竴鏉℃槸"蹇呴』绛�"鐨勶細涓嬮潰绗� 3 姝ョ殑鐘舵�佹満璇荤殑灏辨槸 phase1 浜у嚭鐨勪笢瑗�
     *   锛坙eft_ok / right_ok / curr_left / curr_right / start_row_width /
     *    浠ュ強 left_fold_flag 绛夋嫄鐐规爣蹇楋級锛屼笉绛夊氨娌℃湁鏈抚鐨勬暟鎹彲鐢ㄣ��
     * 鈽� TRACK_CPU1_ENABLE = 0 鏃� phase1 鐣欏湪鏈満鎵ц 鈥斺�� 閭ｆ槸鐢ㄦ潵鍗曠嫭楠岃瘉
     *   "鎶� trackline() 鎷嗘垚涓ゆ"杩欎釜绾満姊伴噸鏋勭殑锛堣 track.h 閲屽紑鍏崇殑璇存槑锛夈�� */
#if TRACK_CPU1_ENABLE
    ipc_run(IPC_CMD_PHASE1, 0);
#else
    track_frame_phase1();
#endif

    /* ---- 1.5 鍋滆溅妫�娴嬶紙鏂戦┈绾挎壂绾匡紝瑙� stop.c锛� ----
     * 瀹冨彧璇� image_use锛�= phase1 鍒氬啓濂界殑 binary_img锛夛紝涓嶅啓浠讳綍涓滆タ銆佷笉鍙備笌寰嚎銆�
     * 瀹冭繖涓�甯х殑缁撴灉锛坰top_zebra_flag锛変笅闈㈢ 3 姝ョ殑鐘舵�佹満瑕佺敤 鈥斺��
     * 鍒ゅ埌鏂戦┈绾挎椂鎶戝埗鍗佸瓧鍒ゆ嵁锛堟枒椹嚎鐨勬í鏉′細璁╁叓閭诲煙鍦ㄨ竟绾夸笂"鎷�"鍑哄幓锛�
     * 浜х敓鍜屽崄瀛椾竴鏍风殑鎷愮偣璞￠檺锛夛紝鎵�浠ヤ笉鑳芥尓鍒扮姸鎬佹満涔嬪悗銆�
     * 鍋滆溅鍔ㄤ綔鏈韩锛堝弽鎷栧埗鍔� 鈫� 鍋滀綇锛夊湪 cpu0_main.c 鐨勪富寰幆閲岀敱 stop_update() 鍋氾紱
     * 鍋滀綇涔嬪悗鎸� F5 鏀捐锛岃 stop_release()銆�
     *
     * 鈽� 浣嶇疆璇存槑锛堝弻鏍告媶鍒嗗悗锛夛細杩欎竴鍙�**蹇呴』鎺掑湪 phase1 涔嬪悗** 鈥斺�� 瀹冭鐨勬槸 phase1
     *   鍒氫簩鍊煎寲鍑烘潵鐨勯偅涓�甯у浘锛屾帓鍦� phase1 涔嬪墠璇诲埌鐨勫氨鏄笂涓�甯х殑鏃у浘銆�
     *   瀹冨拰鍏偦鍩熸悳绾夸箣闂存病鏈変换浣曞叡浜璞★紙涓よ�呴兘鍙鍚屼竴寮犱簩鍊煎浘锛屽悇鑷啓鑷繁鐨�
     *   stop_* / 杈圭嚎鏁扮粍锛夛紝鎵�浠�"鍏堟悳绾裤�佸悗鎵嚎"涓庢媶鍒嗕箣鍓�"鍏堟壂绾裤�佸悗鎼滅嚎"绛変环銆�
     *
     * 鈽� 涓嬮潰杩欎袱鍙ユ槸**娲荤殑璋冪敤**锛屼笉鏄敞閲婃帀鐨勩�傦紙鍘熸潵杩欓噷鏈変竴鍙�"stop_scan() 鐜板湪
     *   鏄敞閲婃帀鐨勭姸鎬�"鐨勬敞閲婏紝閭ｅ彞涓庝唬鐮佷笉绗︺�佸凡鍒犻櫎 鈥斺�� 浠ヤ唬鐮佷负鍑嗐�傦級 */
    stop_scan();

    /* ---- 鍑虹晫鎵嚎锛堣 code/stop.h 鐨勩�屽嚭鐣屼繚鎶ゃ�嶄竴鑺傦級----
     * 涓ら亾鍒ゆ嵁锛氳捣濮嬭鍏ㄥ鍏ㄩ粦锛圓锛夛紝浠ュ強璧峰琛屽線涓� 8 琛屻�佹涓� 卤8 鍒楃殑澶氳榛戯紙B锛夈��
     * 鍜屾枒椹嚎鎵嚎涓�鏍凤細蹇呴』绱ц窡浜屽�煎寲锛堣鐨勬槸鍒氬啓濂界殑 image_use锛夛紝鍙涓嶅啓銆�
     * 涓嶅弬涓庡惊绾裤�傜粨鏋� stop_oob_flag / stop_oob_near_flag 鐢� cpu0_main.c 涓诲惊鐜噷鐨�
     * stop_update() 娑堣垂鍘诲弽鎷栧埞杞� 鈥斺�� 涓ら亾鍒ゆ嵁閮借**杩炵画鍛戒腑 10 甯�**
     * 锛圫TOP_OOB_CONFIRM_FRAMES锛夋墠鐪熷埞锛岃 stop.h 鐨勩�屽嚭鐣屼繚鎶ゃ�嶃��
     * 鈽� 浣嶇疆杩樻湁涓�灞傝绌讹紙2026-10-07 鏄庣‘锛屽拰鍙傝�冨伐绋嬪悓涓�鏉＄悊鐢憋級锛氬畠蹇呴』鎺掑湪
     *   绗� 2 / 绗� 4 姝ョ殑**琛ョ嚎涔嬪墠** 鈥斺�� 琛ョ嚎浼氬線浜屽�煎浘涓婅ˉ鍑虹櫧绾匡紙瑙勫垯 B 鏀剁嚎銆�
     *   鐜矝琛ョ嚎閮界畻锛夛紝琛ヤ笂鍘荤殑绾挎濂借兘鎶�"杞﹀簳涓嬫暣鐗囬粦"杩欎釜璇佹嵁鐩栨帀銆傜幇鍦ㄨ繖涓�鍙�
     *   鍦ㄨ捣濮嬬偣鎼滅储涔嬪墠锛屽ぉ鐒舵弧瓒筹紱浠ュ悗璋佽鎸姩瀹冿紝杩欐潯涓嶈兘鐮淬�� */
    stop_scan_oob();

    /* ---- 3. 鐘舵�佹満 ---- */
    state_frame_cnt++;

    /* 鍗佸瓧閲嶅叆閿佸瓨鐨勫�掕鏃讹紙瑙� track.h 鐨� CROSS_REENTRY_LOCK_FRAMES锛夈��
     * 鈽� 鏀惧湪 switch **涔嬪墠**銆佷笖**涓嶆寫鐘舵��**锛氬畠鏁扮殑鏄�"瀹炲疄鍦ㄥ湪杩囧幓浜嗗嚑甯�"锛�
     *   鍙湪 NORMAL 閲屽噺鐨勮瘽锛屽嚭瀹屽崄瀛楃揣鎺ョ潃杩涗竴涓幆宀涘氨浼氭妸鍊掕鏃跺喕浣忥紝
     *   绛夌幆宀涜蛋瀹屽啀鍥炲埌 NORMAL 鏃堕攣杩樻病鍒版湡 鈥斺�� 鎸＄殑灏变笉鏄�"鍒氬嚭鍗佸瓧閭ｅ嚑甯�"锛�
     *   鑰屾槸"绂讳笂涓�涓崄瀛楁渶杩戠殑閭ｄ釜鐪熷崄瀛�"浜嗐�傚仠杞︽湡闂达紙trackline() 鏁存涓嶈窇锛�
     *   瀹冧笉鍔紝鏀捐鏃剁敱 track_reset() 娓� 0銆� */
    if (cross_reentry_lock)
        cross_reentry_lock--;

    switch (track_state)
    {

    /* ================================================================
     *  NORMAL 鈥� 姝ｅ父寰抗
     *  宸︾幆宀涘叆鍙ｏ細妫�娴嬪埌宸︽嫄鐐瑰嵆杩� ENTRY_LEFT_DETECT锛堟棤鐐规暟闂ㄩ檺銆佹棤闃叉姈锛�
     *  鍙崇幆宀涘叆鍙ｏ細涓庡乏渚ч暅鍍忥紝鍙虫嫄鐐� + 宸﹁竟鐣屾湁鏁堜笖鏃犲乏鐜矝鎷愮偣鍗宠繘鍏�
     * ================================================================ */
    //瑕佸啓涓�涓崄瀛楃殑锛屽彲浠ヨ瘯涓�涓嬪湪鎵笉鍒扮嚎鐨勬椂鍊欐壂杩滅嚎锛屾垨鑰呮悶涓�涓娴嬭竟绾垮欢浼告柟鍚戞娴嬶紙瀹规槗鍦ㄥ集閬撳嚭闂锛�
    case TRACK_STATE_NORMAL:
    {
        /* 鎸佺画鏇存柊鍙傝�冧綅缃� */
        if (right_ok && curr_right != -1)
            ref_right_pos = curr_right;
        if (left_ok && curr_left != -1)
            ref_left_pos = curr_left;

        /* ================================================================
         *  鍗佸瓧妫�娴� 鈥斺�� 蹇呴』鎺掑湪鐜矝鍏ュ彛鍒ゅ畾涔嬪墠
         *
         *  鍒ゆ嵁鏈綋鍦� detect_corner_by_edge() 灏鹃儴绠楀ソ锛堝乏鍙抽兘鏈夋嫄鐐癸紝鎴�
         *  鍗曡竟鏈夋嫄鐐逛笖鍙︿竴渚у惊绾跨偣鏁� <= CROSS_OTHER_EDGE_MAX锛夛紝杩欓噷鍙仛
         *  鐘舵�佸垏鎹€��
         *
         *  涓轰粈涔堣鎻愬墠锛氬崟杈规嫄鐐圭殑鍗佸瓧鍚屾牱浼氭妸 left_fold_flag 缃捣鏉ワ紝
         *  涓嬮潰閭ｆ潯 `left_fold_flag && right_ok` 浼氭姠鍏堟妸瀹冨垽鎴�
         *  ENTRY_LEFT_DETECT锛屽崄瀛楀氨鍐嶄篃杩涗笉鍘讳簡銆�
         *
         *  鏁㈡彁鍓嶇殑鍓嶆彁鏄崄瀛楀垽鎹笉浼氳鍚炵幆宀涘叆鍙ｏ細鍏ョ幆鏃跺彸杈圭晫鏄繛缁�
         *  鐩寸嚎锛堟棤鎷愮偣锛変笖 R_edge_count 杩滃ぇ浜庨槇鍊硷紝涓夋潯鍒ゆ嵁閮戒笉鎴愮珛銆�
         *
         *  reset_ring_state() 鏄繀椤荤殑 鈥斺�� conf_cnt 鏄法鐘舵�佺暀涓嬫潵鐨勶紝
         *  涓嶆竻闆剁殑璇濊繘 CROSS 鐨勭涓�甯у氨鍙兘鐩存帴婊¤冻鏌愪釜鐜矝缃俊搴﹂棬闄�
         *  鑰岀珛鍒诲垏璧般�傦紙鍗佸瓧涓撳睘鐨� RING_CONF_CROSS_EXIT 閭ｆ潯鍒ゆ嵁宸查殢
         *  閫�鍑烘満鍒朵竴璧峰垹闄ゃ�傦級
         *
         *  鈽� cross_reset_flags() 涔熸槸蹇呴』鐨勶紙2026-09-26 鍔狅級锛氬畠娓呯殑鏄� **search.c 鐨�**
         *    涓や釜鍗佸瓧鏍囧織浣� 鈥斺�� cross_flag锛�"杩欎竴瓒熷凡缁忚繘杩囪矾鍙ｄ簡"锛夊拰 cross_break_flag銆�
         *    鈽� 鍒嬁涓嬮潰閭ｅ彞 `cross_corner_flag = 0` 褰撳畠鐨勬浛浠ｏ細閭ｆ槸**鏈枃浠惰嚜宸辩殑**
         *      鎷愮偣鏍囧織锛�"鏈抚鎷愮偣鍒ゅ埌浜嗗崄瀛�"锛夛紝鍜� search.c 閭ｄ袱涓槸涓ゅ洖浜嬨��
         *      2026-09-29 涔嬪墠涓よ�呭悓鍚嶉兘鍙� cross_flag锛岄潬 static 閬斀鍖哄垎 鈥斺�� 闅滅溂娉曪紝
         *      宸茬粡浠庢湰鏂囦欢杩欎竴渚ф敼鍚嶄负 cross_corner_flag 鎷嗗紑浜嗭紙瑙佸畠鐨勫畾涔夊锛夈��
         *    娈嬬暀鐨� search.c 鐨� cross_flag = 1 浼氳涓嬩竴瓒熻繘璺彛鐨勭涓�甯у氨琚�
         *    cross_follow() 褰撴垚"宸茬粡鍑鸿矾鍙ｄ簡"銆佺珛鍒荤疆 cross_break_flag 鎶婅溅韪㈠洖
         *    NORMAL锛氱涓�娆″崄瀛楄蛋 cross_follow()銆佺浜屾璧板叓閭诲煙涓嚎锛屼袱娆¤涓轰笉涓�鑷淬��
         *
         *  鈽� 閲嶅叆閿佸瓨锛圕ROSS_REENTRY_LOCK_FRAMES锛岃 track.h锛夛細鍑鸿矾鍙ｉ偅鍑犲抚
         *    璺彛鐨勬嫄鐐硅繕鍦ㄧ敾闈笅鍗婂尯锛屾嫄鐐瑰垽鎹紙cross_corner_flag锛変細绔嬪埢鎶婅溅鍐嶆媺鍥�
         *    CROSS锛涜�岄偅鏃跺厜闈� cross_reset_flags() 鎶� search.c 鐨� cross_flag 娓呭共鍑�浜�
         *    鍙嶈�屾洿鍗遍櫓 鈥斺�� 杞﹀凡鍦ㄦ甯歌禌閬撲笂銆佽捣濮嬭姘歌繙鏈夊弻杈癸紝閭ｄ釜 cross_flag 姘歌繙
         *    绔嬩笉璧锋潵锛宑ross_break_flag 涔熷氨姘歌繙绛変笉鍒帮紝杞︿細**姘镐箙鍋滃湪 CROSS**
         *    锛圕ROSS 鍙墿杩欎竴涓嚭鍙ｏ級锛岀幆宀涘彧鑳戒粠 NORMAL 杩涳紝璺熺潃涓�璧锋姤搴熴��
         *    閿佸瓨鏈熷唴鑰佽�佸疄瀹炲湪 NORMAL 寰抗锛岀瓑鎷愮偣璧板嚭鐢婚潰銆�
         * ================================================================ */

        if (cross_corner_flag && cross_reentry_lock == 0)
        {
            if (stop_zebra_flag)
            {
                cross_corner_flag = 0;
                break;
            }

            track_state = TRACK_STATE_CROSS;
            reset_ring_state();
            cross_reset_flags();
            cross_corner_flag = 0;
            break;
        }

        /*
         * 鐜矝鍏ュ彛妫�娴� 鈥� 鎷愮偣棰勮锛�
         *
         *   宸︾幆宀涳細妫�娴嬪埌宸︽嫄鐐癸紙left_fold_flag锛夌珛鍗宠繘 ENTRY_LEFT_DETECT 鈥斺��
         *   涓嶇湅宸﹁竟鐣岀偣鏁般�佷笉鐪嬪彸杈圭晫鐐规暟銆佷篃涓嶇瓑缃俊搴︺�傛嫄鐐瑰垽鎹湰韬凡缁�
         *   甯︿簡"鍙︿竴鏉¤竟鐣屽悓璞￠檺灏变綔搴�"鐨勫集閬撴姂鍒讹紝鍐嶅彔涓�灞傜煭杈归棬闄愬彧浼�
         *   璁╁叆鐜洿鏅氾紱瑕佸姞鍥為槻鎶栧氨鎶� confidence_add 閭ｅ鎶勫洖鏉ャ��
         *
         *   鍏ュ満鏃舵竻鎺� left_lost_flag锛欴ETECT 闈�"鏈疆宸﹁竟鐣屾秷澶辫繃"纭杞﹀ご
         *   宸茬粡鍘嬪埌鐜矝鍙ｏ紝娈嬬暀鐨� 1 浼氳瀹冭烦杩囪繖涓�姝ョ洿鎺ュ幓寰乏绾裤��
         *
         *   鍙崇幆宀涢暅鍍忓乏渚э細鍙虫嫄鐐癸紙鐜矝鎴栧崄瀛楀瀷锛�+ 宸﹁竟鐣屾湁鏁� + 鏃犲乏鐜矝鎷愮偣锛�
         *   鍛戒腑鍗宠繘鍏ュ彸鍏ュ彛妫�娴嬶紝鍚屾椂娓呮帀鍙充晶涓㈢嚎鍜屽崄瀛楁嫄鐐规爣蹇椼��
         */
        if ((left_fold_flag) && right_ok && !(right_fold_flag || right_cross_flag))
        {
            track_state = TRACK_STATE_ENTRY_LEFT_DETECT;
            reset_ring_state();
            /* 鈽� 鍏ュ満闈欓粯鏈燂紙track.h 鐨� RING_DETECT_HOLD_FRAMES锛夛細澶村嚑甯т粈涔堥兘涓嶅仛銆�
             *   鎸� NORMAL 寰嚎锛岀 3 姝ヤ笅闈㈤偅涓ゆ敮 DETECT 鐨� case 鍥犳鍏堣烦杩囧叆鐜�
             *   閭ｅ嚑鏉″垽鎹�傗槄 瑁呰〃鏀惧湪 reset_ring_state() **涔嬪悗**锛氫互鍚庤皝寰�
             *   reset_ring_state() 閲屽姞娓呰繖涓�椤圭殑璇彞锛屼篃涓嶄細鎶婂垰瑁呬笂鐨勫�兼竻鎺夈�� */
            ring_detect_hold_cnt = RING_DETECT_HOLD_FRAMES;
            left_lost_flag = 0;
            left_cross_flag = 0;
            break;
        }
        else if ((right_fold_flag) && left_ok && !(left_fold_flag||left_cross_flag))
        {
            track_state = TRACK_STATE_ENTRY_RIGHT_DETECT;
            reset_ring_state();
            ring_detect_hold_cnt = RING_DETECT_HOLD_FRAMES;   /* 鈽� 鍚屽乏鍏ュ彛 */
            right_lost_flag = 0;
            right_cross_flag = 0;
            break;
        }
        else
        {
            confidence_add(0);
        }

        /* 鍗佸瓧鍒ゅ畾宸叉彁鍒版湰鍒嗘敮鏈�鍓嶉潰锛堣涓婏級锛岃繖閲屼笉鍐嶉噸澶嶅鐞� cross_corner_flag */
        break;
    }

    /* ================================================================
     *  ENTRY_DETECT 鈥� 鐜矝鍏ュ彛妫�娴�
     *  绛夊緟宸﹁竟鐣�"娑堝け杩囧張閲嶆柊鍑虹幇"锛�**涓旇捣濮嬭鍙岃竟瀹藉害 < ring_entry_gap_max
     *  锛堣彍鍗� ring 瀛愰〉鐨� gap锛�** 鈫� ENTRY_LEFT_RISE
     *  **鍦ㄥ惊鐨勯偅涓�渚�**锛堟湰鐘舵�佹槸鍙宠竟鐣岋級鍑虹幇鎷愮偣
     *  锛坮ight_fold_flag || right_cross_flag锛夈�佹垨閭ｄ竴渚х偣鏁板お灏戯紙<= 30锛夆啋 CROSS
     *  锛堜袱鏉￠兘鏄� 2026-10-11 鍔犵殑锛岀悊鐢辫鏈� case 閲岀殑璇存槑锛�
     *  锛堣秴鏃� / 鍙宠竟鐣屾寔缁涪澶� 鈫� 閫�鍥� NORMAL锛氶偅涓ら亾閫冪敓鍙ｈ繕娌℃帴绾匡紝瑙� track.h锛�
     *
     *  鈽� 澶� RING_DETECT_HOLD_FRAMES 甯ф槸**鍏ュ満闈欓粯鏈�**锛堣 track.h锛夛細杩欏嚑甯ф寜
     *    NORMAL 寰嚎锛屽彧鏈変笂闈㈤偅涓ゆ潯 鈫� CROSS 鐓у父鐢熸晥锛�"鈫� ENTRY_LEFT_RISE"
     *    閭ｄ竴鍙ヨ绛夐潤榛樻湡杩囧畬銆�
     * ================================================================ */
    case TRACK_STATE_ENTRY_LEFT_DETECT:
        {
            if(!left_ok)
            {
                left_lost_flag = 1;
            }
            /* 鈽� 2026-10-11 鍔狅細**鍦ㄥ惊鐨勯偅涓�渚�**鍑虹幇鎷愮偣 鈫� 褰撳崄瀛楀鐞嗐��
             *   鏈姸鎬佸惊鐨勬槸**鍙宠竟鐣�**锛堢 5 姝� mode2 閭ｅ紶琛細ENTRY_LEFT_DETECT 鈫�
             *   SEARCH_MODE_RIGHT锛夛紝鍘熸潵鍙湅 right_cross_flag锛堝崄瀛楀瀷鎷愮偣锛夛紝鐜板湪
             *   right_fold_flag锛堢幆宀涘瀷鎷愮偣锛変篃绠椼��
             *   杩欎竴鏉＄殑閬撶悊涓嶆槸"鍙︿竴渚ф湁鎷愮偣灏变竴瀹氭槸鍗佸瓧"锛岃�屾槸锛氳繘鏈姸鎬佺殑鍏ュ満
             *   鏉′欢鏈潵灏辫姹傝繖涓�渚�**娌℃湁**鎷愮偣锛圢ORMAL 鍒嗘敮閭ｅ彞
             *   `!(right_fold_flag || right_cross_flag)`锛夛紝鎵�浠ヨ繘鏉ヤ箣鍚庡畠鍙堝嚭鐜帮紝
             *   涓嶇鍝竴绉嶏紝閮借鏄�"杩欎笉鏄垰鎵嶅垽鐨勯偅涓乏鐜矝鍏ュ彛" 鈥斺�� 鍙宠竟鐣屽張鎷愬張鏂紝
             *   鍜屽崄瀛楅暱寰椾竴鏍凤紝灏辨寜鍗佸瓧璧帮紝鍒啀鎷垮畠褰撶幆宀涘惊绾裤��
             *   鈽� 鍗曞抚鍗冲垏銆佷笉绛夐槻鎶栵細鎷愮偣鍒ゆ嵁鏈韩甯﹀悓璞￠檺鐨勫集閬撴姂鍒讹紝NORMAL 閲�
             *     杩� DETECT / 杩� CROSS 涔熼兘鏄崟甯у彛寰勶紱瑕侀槻鎶栧緱鍙﹀姞璁℃暟鍣紝鐜板湪涓嶅姞銆� */
            if(right_fold_flag || right_cross_flag)
            {
                track_state = TRACK_STATE_CROSS;
                reset_ring_state();
                cross_reset_flags();   /* 杩� CROSS 灏卞緱娓呴偅涓や釜鏍囧織浣嶏紝鐞嗙敱瑙� NORMAL 鍒嗘敮 */
                left_lost_flag = 0;
                /* 鈽� 杩欏彞 break 涓嶈兘鐪侊細涓� break 鐨勮瘽涓嬮潰閭ｉ亾鍏ョ幆瀹藉害鍒ゆ嵁浼氭帴鐫�
                 *   鎵ц锛屼袱涓潯浠跺悓鏃舵垚绔嬫椂浼氭妸鍒氬垏濂界殑 CROSS 瑕嗙洊鎴�
                 *   ENTRY_LEFT_RISE 鈥斺�� track_state 鏄悓涓�涓彉閲忥紝鍚庡啓鐨勮耽銆� */
                break;
            }
            /* 鈽� 2026-10-11 鍔狅細闈炰涪杈归偅涓�渚э紙宸︾幆宀� = 鍙宠竟鐣岋級鐨勭偣鏁板お灏� 鈫� 褰撳崄瀛楀鐞嗐��
             *   鐜矝鍙ｆ槸**鍗曡竟**琚悆鎺夛細涓㈢殑閭ｄ晶娌′簡锛屽彟涓�渚у簲褰撹繕鏄竴鏉″畬鏁磋竟绾�
             *   锛堟弧鍊肩害 97锛夛紱涓よ竟閮戒笉瀹屾暣灏辫鎸夊崄瀛楄蛋銆�
             *   鈽� 涓轰粈涔堜笉鍙犲埌 NORMAL 鐨勫叆鍦哄垽鎹笂锛堥偅杈规槸 `R_edge_count > 100`锛夛細
             *     閭ｄ細鎶�"鍙︿竴渚х偣鏁�"鍙樻垚鐪熺幆宀涚殑鍏ュ満闂ㄦ锛屽叆鍦洪偅涓�鍒绘病鍒� 100 灏辫繘涓嶄簡
             *     鐜紙瑙� NORMAL 閭ｆ"鍐嶅彔涓�灞傜煭杈归棬闄愬彧浼氳鍏ョ幆鏇存櫄"锛夈�傛斁鍦� DETECT
             *     閲屽彧瀵�"宸茬粡寮�杩涘幓"鐨勫抚鐢熸晥锛屼笉鎷栨參鐪熷叆鐜��
             *   鈽� 闂ㄩ檺 30锛氳繘鏈姸鎬佹椂杩欎竴渚т竴瀹� > 100锛圢ORMAL 鐨勫叆鍦烘潯浠朵繚璇佺殑锛夛紝
             *     鎵�浠ュ彧鍙兘鍦ㄥ紑杩涘幓涔嬪悗鐐规暟鎺変笅鏉ユ椂鎵嶅懡涓紱30 鈮� 涓�鏉℃弧鍊艰竟绾跨殑 1/3銆�
             *     锛坉etect_corner_by_edge() 閲岄偅娈� `CROSS_OTHER_EDGE_MAX` 鍚屾棌鍒ゆ嵁鐜板湪
             *     鏄�**鏁存娉ㄩ噴鎺夌殑**锛屽埆鐓х潃瀹冭皟锛涜璋冨氨鐪嬪睆骞曚笂 y=80 閭ｈ鐨� Rc 璇绘暟銆傦級
             *   鈽� 蹇呴』 break锛堢悊鐢卞悓涓婇偅鍙ワ級锛涜繖閲�**涓嶇湅鍗佸瓧閲嶅叆閿佸瓨**
             *     锛坈ross_reentry_lock锛夛細鏈� case 閲屽彟涓�鏉� 鈫� CROSS 鐨勬敮涔熶笉鐪嬶紝淇濇寔涓�鑷淬�� */
            if (R_edge_count <= 30)
            {
                track_state = TRACK_STATE_CROSS;
                reset_ring_state();
                cross_reset_flags();
                left_lost_flag = 0;
                break;
            }
            /* 鈽� 鍏ュ満闈欓粯鏈燂紙track.h 鐨� RING_DETECT_HOLD_FRAMES锛夆�斺�� 澶村嚑甯т粈涔堥兘涓嶅仛銆�
             *   鎸� NORMAL 寰嚎锛岃繖涓�甯у埌姝や负姝細**鍙帹杩熶笅闈�"鈫� RISE"閭ｄ竴鍙�**銆�
             *   涓婇潰涓ゆ潯 鈫� CROSS 鐨勫垽鎹紙鎷愮偣 / 寰嚎渚х偣鏁帮級鍜屾洿涓婇潰鐨�
             *   left_lost_flag 璁拌处**閮界収甯歌窇**锛氶潤榛樻湡瑕佹尅鐨勬槸"缁х画寰�鐜矝娴佺▼璧�"锛�
             *   涓嶆槸"鍙戠幇杩欏叾瀹炴槸涓崄瀛�"锛屼篃涓嶆槸"宸﹁竟鐣屼涪杩囨病鏈�"杩欓亾璇佹嵁
             *   锛堣璐︿笉浜х敓浠讳綍鍔ㄤ綔锛岄潤榛樻湡閲岃涓嬬殑涓㈣竟鐓ф牱绠楁暟 鈥斺�� 鍚﹀垯宸﹁竟鐣�
             *   鎭板ソ鍦ㄩ潤榛樻湡閲屼涪浜嗗張鍥炴潵锛岃溅灏卞緱鍐嶇瓑涓�娆′涪杈规墠杩涘緱浜� RISE锛夈��
             *   闈欓粯鏈熼噷杩欏嚑甯х殑鍋忕疆 / 寰嚎妯″紡 / 琛ョ嚎 / 婊ゆ尝鍏ㄦ槸 NORMAL 鐨�
             *   锛堢 4 / 6 姝ュ拰 fill_missing_bound() 閲岀殑 track_in_detect_hold()锛夈�� */
            if (track_in_detect_hold())
                break;

            /* 宸﹁竟鐣�"娑堝け杩囧張閲嶆柊鍑虹幇"鍙鏄庤溅澶村帇鍒颁簡鍙ｅ瓙涓婏紱鍐嶅彔涓�閬撳搴﹀垽鎹細
             * 瀹炴椂閲忓埌鐨勮捣濮嬭鍙岃竟闂磋窛蹇呴』灏忎簬 ring_entry_gap_max锛堣彍鍗� ring 瀛愰〉
             * 鐨� gap锛岄粯璁� 124锛夋墠杩� RISE 寰乏绾裤�俿tart_row_width 鏄 2 姝ヨˉ绾�
             * 鍓嶉噺鐨勭湡瀹炲弻杈归棿璺濓紝閲忎笉鍒板弻杈癸紙-1锛夋垨瀹藉害娌″彉绐勶紙>= 闂ㄩ檺锛夐兘鐣欏湪
             * DETECT 缁х画绛夈��
             * 鈽� 闂ㄩ檺鏄彍鍗曢噷鐨� float锛屽垽鎹寜**鏁存暟鍍忕礌**姣旓細鑿滃崟姝ラ暱 1銆佽寖鍥翠篃鏄�
             *   鏁存暟锛屾墍浠ュ畠涓�瀹氭槸鏁存暟锛屽拰 start_row_width 姣斾笉浼氫涪绮惧害銆� */
            if (left_lost_flag && left_ok &&
                start_row_width > 0 && start_row_width < (int16)ring_entry_gap_max)
            {
                track_state = TRACK_STATE_ENTRY_LEFT_RISE;
                reset_ring_state();
                left_lost_flag = 0;
            }
            break;
        }
    case TRACK_STATE_ENTRY_RIGHT_DETECT:
            {
            /* 闀滃儚宸﹀叆鍙ｏ細璁板綍鍙宠竟鐣屾秷澶便�傚湪寰殑閭ｄ竴渚ф槸**宸﹁竟鐣�**
             * 锛坢ode2 琛細ENTRY_RIGHT_DETECT 鈫� SEARCH_MODE_LEFT锛夛紝瀹冨嚭鐜版嫄鐐�
             * 锛坙eft_fold_flag || left_cross_flag锛夋垨鐐规暟澶皯锛�<= 30锛夆啋 杞崄瀛�
             * 锛堜袱鏉￠兘鏄� 2026-10-11 鍔犵殑锛岀悊鐢变笌宸﹀叆鍙ｅ畬鍏ㄩ暅鍍忥紝瑙佷笂闈㈤偅涓ゆ敮鐨勮鏄庯級銆� */
            if (!right_ok)
            {
                right_lost_flag = 1;
            }
            if (left_fold_flag || left_cross_flag)
            {
                track_state = TRACK_STATE_CROSS;
                reset_ring_state();
                cross_reset_flags();
                right_lost_flag = 0;
                break;
            }
            /* 鍦ㄥ惊鐨勯偅涓�渚ф槸**宸�**杈圭晫锛氱偣鏁板お灏� 鈫� 鍗佸瓧锛堥槇鍊� 30 鐨勬潵鍘嗚宸﹀叆鍙ｉ偅涓�鏀紱
             * 蹇呴』 break 鐨勭悊鐢变篃鍦ㄩ偅杈癸級銆� */
            if (L_edge_count <= 30)
            {
                track_state = TRACK_STATE_CROSS;
                reset_ring_state();
                cross_reset_flags();
                right_lost_flag = 0;
                break;
            }
            /* 鈽� 鍏ュ満闈欓粯鏈� 鈥斺�� 涓庡乏鍏ュ彛瀹屽叏闀滃儚锛氬彧鎺ㄨ繜涓嬮潰"鈫� RISE"閭ｄ竴鍙ワ紝
             *   涓婇潰涓ゆ潯 鈫� CROSS 鐨勫垽鎹拰 right_lost_flag 璁拌处鐓у父璺戙��
             *   鐞嗙敱閫愭潯鍐欏湪宸﹀叆鍙ｉ偅涓�鏀噷銆� */
            if (track_in_detect_hold())
                break;

            /* 鍙宠竟鐣屾仮澶嶄笖鐪熷疄璧峰琛岄棿璺濇敹绐勫悗锛屾墠杩涘叆寰彸绾块樁娈点�� */
            if (right_lost_flag && right_ok &&
                start_row_width > 0 && start_row_width < (int16)ring_entry_gap_max)
            {
                track_state = TRACK_STATE_ENTRY_RIGHT_RISE;
                reset_ring_state();
                right_lost_flag = 0;
            }
            break;
        }


    /* ================================================================
     *  ENTRY_LEFT_RISE 鈥� 鐜矝寰乏绾块樁娈碉紙鍚堝苟鍘� RISE+PEAK+INSIDE+EXIT锛�
     *
     *  妫�娴嬪埌宸﹁竟鐣屽洖鍗囧悗鐩存帴寰乏绾匡紝鐩村埌鍙岃竟鎭㈠鍚庡洖鍒版甯稿惊杩广��
     *
     *  鏍稿績绛栫暐锛�
     *    1. 浠ュ乏杈圭晫涓哄彲闈犲弬鑰冿紝鍙宠竟鐣岀敱閫愯鏍囧畾鍏ㄥ鎺ㄧ畻
     *    2. 涓嚎鍙栬琛屽乏鍙宠竟鐣岀殑涓偣锛岃溅浣撹蛋鐜亾姝ｄ腑
     *    3. 閫�鍑烘潯浠讹細宸﹀彸杈圭晫鍚屾椂鏈夋晥涓旂ǔ瀹� 鈫� 鍙岃竟鎭㈠
     *
     *  杈圭晫涓㈠け澶勭悊锛�
     *    宸﹁竟鐣屼涪澶� 鈫� 閫�鍥� ENTRY_DETECT
     *    瓒呮椂 鈫� 閫�鍥� NORMAL
     * ================================================================ */
    case TRACK_STATE_ENTRY_LEFT_RISE:
    {
        /* ---- 瓒呮椂淇濇姢锛堟牳蹇冩柊澧烇級 ---- */
        if (state_frame_cnt > 210)   // 鍙皟锛�180~250涔嬮棿姣旇緝鍚堥��
           {
               track_state = TRACK_STATE_NORMAL;   // 鎴栬�呭洖 DETECT锛堢湅浣犵瓥鐣ワ級
               reset_ring_state();
               right_lost_flag = 0;
               break;
           }
        /* ---- 宸﹁竟鐣屼涪澶� 鈫� 鐣欏湪 RISE锛屽噺鍋忕疆锛�2026-10-05 鏀癸級 ----
         * 鍘熸潵鏄�"涓㈢嚎绔嬪埢閫�鍥� ENTRY_LEFT_DETECT"锛氶偅涓�鏀妸 track_state 鏀规垚
         * DETECT锛岀 6 姝ヨ鍒扮殑灏辨槸 DETECT銆佸姞鐨勬槸 +detect 鐨�**鍙冲亸** 鈥斺��
         * 杞﹀湪鐜亾閲屽乏绾夸竴涓㈠氨绐佺劧寰�鍙虫墦銆�
         * 鐜板湪涓㈢嚎**鐣欏湪鏈姸鎬�**锛氱 6 姝ュ洜姝ょ涓�娆¤兘璇诲埌"浠嶆槸 RISE 涓�
         * !left_ok"锛屽湪 -rise 涓婂啀鎺ヤ竴鏉� -riselst锛堣彍鍗曞彲璋冿級锛屽厛寰�閲屽帇銆�
         * 绛夊乏杈圭晫鍥炴潵銆傚乏杈圭晫涓�鍥炴潵锛屼笅闈� right_ok 閭ｄ袱鏉″垽瀹氱収甯歌蛋銆�
         * 鈽� 涓㈢嚎鏈熼棿**涓�**鍒ゅ彸杈归偅涓ゆ潯锛氬乏杈圭晫鏄繖涓�闃舵鍞竴鍙俊鐨勪緷鎹紝
         *   瀹冮兘涓嶅彲淇′簡锛宺ight_lost_flag / 杞� LEFT_INSIDE 鍒ゅ嚭鏉ヤ篃娌℃湁鎰忎箟
         *   锛堝彸杈圭晫鏈潵灏辨槸浠庡乏杈圭晫鎸夊浐瀹氬崐瀹芥帹鐨勶級銆�
         * 鈽� 鍏滃簳杩樺湪锛氫笂闈� state_frame_cnt > 210 鐨勮秴鏃剁収鏃х敓鏁堬紝涓�鐩翠笉鍥炴潵
         *   灏卞洖 NORMAL锛屾墍浠ヨ繖涓�鏀逛笉浼氳杞﹀崱鍦� RISE 閲屽嚭涓嶆潵銆�
         * 鈽� 鍘熸潵閭ｅ彞 reset_ring_state() 涓�骞跺幓鎺夛細瀹冨氨鏄竻 state_frame_cnt锛�
         *   鑰岃繖閲岀殑鍚箟宸茬粡浠�"閫�鍑虹姸鎬�"鍙樻垚"鐣欏湪鐘舵��"锛屽啀娓呬竴娆″氨绛変簬鎶�
         *   瓒呮椂鍏滃簳涔熶竴璧锋竻鎺変簡 鈥斺�� 涓㈢嚎甯ф瘡鏉ヤ竴娆″氨褰掗浂锛屾案杩滅瓑涓嶅埌 210銆� */
        if (!left_ok)
            break;
        if(!right_ok || R_edge_count < 100)
        {
            right_lost_flag = 1;
        }
        else if (right_lost_flag && right_ok)
        {
            track_state = TRACK_STATE_LEFT_INSIDE;
            reset_ring_state();
            right_lost_flag = 0;
        }

        break;
    }
    case TRACK_STATE_ENTRY_RIGHT_RISE:
        {
            if (state_frame_cnt > 210)
            {
                track_state = TRACK_STATE_NORMAL;
                reset_ring_state();
                left_lost_flag = 0;
                break;
            }
            /* 鍙宠竟鐣屼涪澶辨椂鐣欏湪 RISE锛屼繚鎸佸抚璁℃暟骞剁敱 riselst 杩藉姞鍙冲亸銆� */
            if (!right_ok)
                break;
            if (!left_ok || L_edge_count < 100)
            {
                left_lost_flag = 1;
            }
            else if (left_lost_flag && left_ok)
            {
                track_state = TRACK_STATE_RIGHT_INSIDE;
                reset_ring_state();
                left_lost_flag = 0;
            }
            break;
        }
    /* ================================================================
     *  LEFT_INSIDE 鈥� 鐜矝鍐呴儴锛堝乏鐜級
     *  闃舵1锛氬彸杈圭晫鍑虹幇鎷愮偣 鈫� 鍒囨崲鍒板惊宸︾嚎妯″紡
     *         姣忓抚璇勪及銆佸懡涓嵆閿佸瓨锛屼笉鍙� state_frame_cnt 淇濇姢甯ч檺鍒�
     *         鍒ゆ嵁锛歳ight_fold_flag锛堝彸杈圭晫杩戠绗簩璞￠檺銆佽繙绔鍥涜薄闄愶級
     *  闃舵2锛氬惊宸︾嚎妯″紡涓嬶紝鍙宠竟鐣�"娑堝け杩囧張鎭㈠" 鈫� EXIT_LEFT_FOUND
     * ================================================================ */
    case TRACK_STATE_LEFT_INSIDE:
    {
        if (right_fold_flag || right_cross_flag)
        {
            left_follow_mode = 1;
            right_lost_flag = 0;
        }
        if (!right_ok)
        {
            right_lost_flag = 1;
        }
        /* ---- 鍓嶅嚑甯т繚鎶わ細鍙繚鎶や笅闈㈢殑鍑虹幆鍒ゅ畾锛屼笉鍐嶆嫤鎴笂闈㈢殑鎷愮偣妫�娴� ---- */
        if (state_frame_cnt < 5)
        {
            break;
        }
        /* =====================================================
         * 猸� 鍑虹幆鏉′欢
         * 蹇呴』锛氬凡杩涘叆寰乏绾挎ā寮� + 鍙宠竟鈥滄浘缁忎涪澶辫繃鈥� + 鐜板湪鎭㈠
         * ===================================================== */
        if (left_follow_mode && right_lost_flag && right_ok)
        {
            confidence_add(1);
            if (conf_cnt >= RING_CONF_EXIT_DONE)
            {
                 track_state = TRACK_STATE_EXIT_LEFT_FOUND;
                 reset_ring_state();
                 right_lost_flag = 0;
                 left_follow_mode = 0;
            }
        }
        else
        {
            confidence_add(0);
        }
        break;
    }
    case TRACK_STATE_RIGHT_INSIDE:
        {
            /* 澶嶇敤鐜版湁寰嚎閿佸瓨锛氬彸鐜矝涓畠琛ㄧず寰彸绾匡紝鐘舵�佸浣嶆椂鍚屾牱娓呴浂銆� */
            if (left_fold_flag || left_cross_flag)
            {
                left_follow_mode = 1;
                left_lost_flag = 0;
            }
            if (!left_ok)
            {
                left_lost_flag = 1;
            }
            /* 鍜屽乏鐜矝涓�鑷达細鍏堣褰曟嫄鐐瑰拰涓㈢嚎锛屽墠 5 甯у彧淇濇姢鍑虹幆鍒ゅ畾銆� */
            if (state_frame_cnt < 5)
            {
                break;
            }
            if (left_follow_mode && left_lost_flag && left_ok)
            {
                confidence_add(1);
                if (conf_cnt >= RING_CONF_EXIT_DONE)
                {
                    track_state = TRACK_STATE_EXIT_RIGHT_FOUND;
                    reset_ring_state();
                    left_lost_flag = 0;
                    left_follow_mode = 0;
                }
            }
            else
            {
                confidence_add(0);
            }
            break;
        }
    case TRACK_STATE_EXIT_RIGHT_FOUND:
    {
        /* 闀滃儚宸﹀嚭鍙ｏ細鍙宠竟鐣屽啀娆′涪澶卞悗锛屽弻杈规仮澶嶆墠鍥� NORMAL銆� */
        if (!right_ok)
        {
            right_lost_flag = 1;
        }
        if (right_lost_flag && left_ok && right_ok)
        {
            track_state = TRACK_STATE_NORMAL;
            right_lost_flag = 0;
            reset_ring_state();
        }
        break;
    }
    case TRACK_STATE_EXIT_LEFT_FOUND:
        {
            if (!left_ok)
            {
                left_lost_flag = 1;
            }
            if(left_lost_flag && right_ok && left_ok)
            {
                track_state = TRACK_STATE_NORMAL;
                left_lost_flag = 0;
                reset_ring_state();
            }
            break;
        }
    /* ================================================================
     *  CROSS 鈥� 鍗佸瓧璺彛
     *
     *  浠庤繘杩欎釜鐘舵�佸紑濮嬶紝杈圭嚎瀵绘壘涓庡惊绾�**鍏ㄩ儴**鐢� cross_follow() 璐熻矗
     *  锛堟渶闀跨櫧鍒楁壂绾挎硶锛屾壂鍘熷浘鍙ｅ緞鐨� image_use锛夛紝鏈伐绋嬬殑鍏偦鍩熸悳绾裤�佽ˉ绾裤��
     *  calculate_midline_deviation() 鍦ㄨ繖涓姸鎬佷笅 涓�姒備笉璺戙��
     *  瑙� trackline() 绗� 2銆�4 姝ョ殑涓や釜鍒嗘敮銆�
     *
     *  绗� 2 姝ョ殑 left_ok / right_ok 鍦� CROSS 涓嬩笉鍐嶆洿鏂帮紙鍠傚畠浠殑閭ｄ袱涓嚱鏁�
     *  鏃╅殢閫�鍑烘満鍒跺垹浜嗭級锛屾湰鐘舵�佷篃涓嶈瀹冧滑銆�
     *
     *  鈽� 鍑哄彛鍙湁 cross_break_flag 杩欎竴涓紙2026-09-25 鎺ヤ笂鐨勶級锛歝ross_follow()
     *    鍦�"杩欎竴瓒熷凡缁忚繘杩囪矾鍙ｄ簡"锛坰earch.c 鐨� cross_flag锛変箣鍚庯紝鍐嶇湅鍒拌捣濮嬭閲嶆柊鏈�
     *    鍙岃竟灏辩疆瀹� 鈥斺�� 瑙� search.c 閭ｄ袱涓爣蹇椾綅鐨勮鏄庛��**娌℃湁瓒呮椂**锛屾墍浠�
     *    涓婇潰閭ｄ釜閲嶅叆閿佸瓨锛圕ROSS_REENTRY_LOCK_FRAMES锛夋槸蹇呴渶鐨勶細娌℃湁瀹冪殑璇�
     *    "鍑鸿矾鍙ｉ偅鍑犲抚鍙堣鎷愮偣鎷夊洖鏉�"浼氳閭ｄ釜 cross_flag 姘歌繙绔嬩笉璧锋潵锛岃溅姘镐箙鍋滃湪
     *    CROSS 鍑轰笉鍘汇��
     *
     *  鍘嗗彶涓婅繖閲屽垹杩囩殑鍒ゆ嵁涓�鍏变笁濂楋紝閮藉埆鍐嶅線鍥炴崱锛�
     *   路 left_ok && right_ok锛坈ross_left_ok/right_ok锛夆�斺�� 閭ｄ袱涓嚱鏁版棭宸插垹闄わ紱
     *   路 瓒呮椂 RING_TIMEOUT_CROSS 甯э紱
     *   路 璧峰琛�"绗簩娆＄瓑浜� 48"锛圕ROSS_EXIT_ROW / cross_below_exit_row /
     *     RING_CONF_CROSS_EXIT / out_point / cross_reached_normal /
     *     cross_start_row_live 涔熼殢瀹冧竴璧峰垹浜嗭級銆�
     * ================================================================ */
    case TRACK_STATE_CROSS:
    {
        if(cross_break_flag == 1)
        {
            track_state = TRACK_STATE_NORMAL;
            /* 鈽� 杩欓噷蹇呴』鐢� cross_reset_flags()锛屼笉鑳藉彧鍐� cross_break_flag = 0锛�
             *   鍏夋竻 break 鐨勮瘽 search.c 鐨� cross_flag锛�"杩欎竴瓒熷凡缁忚繘杩囪矾鍙ｄ簡"锛変細鐣欐垚 1锛�
             *   涓嬩竴瓒熻繘 CROSS 鐨勭涓�甯� cross_follow() 灏卞垽鎴�"宸茬粡鍑鸿矾鍙ｄ簡"銆�
             *   绔嬪埢鍐嶆妸 break 缃捣鏉� 鈥斺�� 绗竴娆″崄瀛楃敤 cross_follow() 璧般��
             *   绗簩娆¤韪㈠洖 NORMAL 鐢ㄥ叓閭诲煙涓嚎璧帮紝涓ゆ琛屼负涓嶄竴鑷淬�� */
            cross_reset_flags();
            cross_nearest_double_row = -1;
            /* 鍘嬩綇閲嶅叆锛岀瓑璺彛鐨勬嫄鐐逛粠鐢婚潰涓嬪崐鍖鸿蛋鍑哄幓锛堣 track.h 鐨�
             * CROSS_REENTRY_LOCK_FRAMES锛夈�備笉鍔犵殑璇濆集涓�涓嬪張杩� CROSS锛�
             * 鑰岄偅鏃堕偅涓� cross_flag 绔嬩笉璧锋潵 鈫� 姘镐箙 CROSS銆� */
            cross_reentry_lock = CROSS_REENTRY_LOCK_FRAMES;
        }
        break;
    }

    } /* switch(track_state) 缁撴潫 */

    /* ---- 4. 杈圭嚎瀵绘壘 + 鍋忓樊锛堟寜鏈�缁堢姸鎬佷簩閫変竴锛� ----
     *
     *  涓庣 2 姝ョ殑鍒嗘敮涓�鑷达紝鍖哄埆鏄繖閲岃鐨勬槸鐘舵�佹満璺戝畬涔嬪悗鐨� track_state锛�
     *  CROSS 鍦ㄧ姸鎬佹満閲屽彲鑳藉垰琚垏杩涙潵锛屾墍浠ヨ繖涓垎鏀繀椤诲湪鐘舵�佹満涔嬪悗銆�
     */
    if (track_state == TRACK_STATE_CROSS)
    {
        /* 鍗佸瓧寰嚎锛氭渶闀跨櫧鍒楁壂绾挎硶涓�鎶婂仛瀹岋紙鎵嚎 + 涓㈢嚎鍏滃簳 + 閫愯涓嚎 + 鍋忓樊锛夛紝
         * 缁撴灉宸叉槸 188 鍙ｅ緞銆佷笌涓嬮潰鍚岄噺绾插悓绗﹀彿锛屾帶鍒朵晶涓嶇敤鏀癸細
         * cpu0_main.c 璇荤殑灏辨槸杩欎釜鍏ㄥ眬 deviation銆�
         * 鈽� 鐣欏湪 CPU0锛氬畠鍙湪鐘舵�佹満**涔嬪悗**鎵嶅彲杈撅紝鑰屼笖鍜屽叓閭诲煙閭ｆ潯璺簰鏂ャ�� */
        deviation = cross_follow();

        /* 鈽� 杩欎竴甯ф病鏈夌浜岄亶鎼滅嚎锛屼絾**浠嶇劧鐓у彂涓�鏉� PHASE2**锛堝甫 IPC_SEARCH_NONE
         *   鍝ㄥ叺锛孋PU1 鏀跺埌鍚庝粈涔堥兘涓嶅仛銆佺洿鎺ュ簲绛旓級鈥斺�� 涓虹殑鏄繚鎸�"姣忓抚涓�闂竴绛�"
         *   涓ユ牸閰嶅钩锛歱hase2_cnt 姣忓抚閮� +1锛屽睆骞曚笂鍙互鐩存帴鍜屽抚鏁板鐓э紝
         *   "杩欎竴甯ф湁娌℃湁琚潤榛樻紡鎺�"灏卞彉鎴愪竴鐪艰兘鐪嬪嚭鏉ョ殑浜嬨��
         *   鐪佽繖涓�鏉℃秷鎭崲涓嶆潵浠�涔堬紝浣嗕細璁╅厤骞虫鏌ュけ鏁堛�� */
#if TRACK_CPU1_ENABLE
        ipc_run(IPC_CMD_PHASE2, IPC_SEARCH_NONE);
#endif
    }
    else
    {
        /* 鎸夋渶缁堢姸鎬侀�夋嫨鎼滅储妯″紡銆�
         * 鈽� 涓庢媶鍒嗕箣鍓嶅敮涓�鐨勫尯鍒細杩欓噷涓嶅啀鐩存帴鎶婃ā寮忓啓杩� search_mode
         *   锛堥偅宸茬粡鏄� CPU1 鐨勭鏈夐噺锛夛紝鑰屾槸閫夎繘鏈湴鐨� mode2銆侀�氳繃鏍搁棿鍛戒护閫佺粰
         *   CPU1锛岀敱 track_cpu1_service() 璧嬬粰 search_mode 涔嬪悗鍐嶈皟
         *   track_frame_phase2()銆傞�夋ā寮忕殑鍒ゆ嵁闄や簡涓嬮潰涓や釜 detect 鐨�
         *   **鍏ュ満闈欓粯鏈�**锛�2026-10-14 鍔狅紝閭ｅ嚑甯ф寜 NORMAL 璧颁腑浣嶆ā寮忥級涔嬪
         *   涓�涓瓧娌℃敼銆� */
        uint8 mode2 = (uint8)SEARCH_MODE_MIDDLE;   /* 鍏滃簳锛涗笅闈� 10 涓姸鎬佸叏瑕嗙洊 */

        switch (track_state)
        {
        case TRACK_STATE_NORMAL:
        case TRACK_STATE_CROSS:
            mode2 = (uint8)SEARCH_MODE_MIDDLE;
            break;

        case TRACK_STATE_LEFT_INSIDE:
            mode2 = (uint8)(left_follow_mode ? SEARCH_MODE_LEFT : SEARCH_MODE_MIDDLE);
            break;

        case TRACK_STATE_RIGHT_INSIDE:
            /* 鐜唴閿佸瓨澶嶇敤鐜版湁鍙橀噺锛屽彸鐜矝鎸夊彸杈圭晫寰嚎銆� */
            mode2 = (uint8)(left_follow_mode ? SEARCH_MODE_RIGHT : SEARCH_MODE_MIDDLE);
            break;

        case TRACK_STATE_ENTRY_RIGHT_RISE:
        case TRACK_STATE_EXIT_LEFT_FOUND:
            mode2 = (uint8)SEARCH_MODE_RIGHT;
            break;

        case TRACK_STATE_ENTRY_LEFT_RISE:
        case TRACK_STATE_EXIT_RIGHT_FOUND:
            mode2 = (uint8)SEARCH_MODE_LEFT;
            break;

        /* 鈽� 涓や釜 detect 鍦�**鍏ュ満闈欓粯鏈�**閲屾寜 NORMAL 璧颁腑浣嶆ā寮忥紙track.h 鐨�
         *   RING_DETECT_HOLD_FRAMES锛夆�斺�� 閭ｅ嚑甯т笉鍒囧崟杈瑰惊绾匡紝姝ｅ父鍙岃竟鎼滅嚎銆� */
        case TRACK_STATE_ENTRY_LEFT_DETECT:
            mode2 = (uint8)(track_in_detect_hold() ? SEARCH_MODE_MIDDLE
                                                   : SEARCH_MODE_RIGHT);
            break;

        case TRACK_STATE_ENTRY_RIGHT_DETECT:
            mode2 = (uint8)(track_in_detect_hold() ? SEARCH_MODE_MIDDLE
                                                   : SEARCH_MODE_LEFT);
            break;
        }

        /* 绗簩閬嶆悳绾� + 鎷愮偣#2锛堣窇鍦� CPU1锛岃 track_frame_phase2()锛夈��
         * 鈽� 杩欎竴鏉′篃鏄�"蹇呴』绛�"鐨勶細涓嬮潰 calculate_midline_deviation() 璇荤殑
         *   midline_by_row / 杈圭嚎鏁扮粍灏辨槸瀹冧骇鍑虹殑锛岃�屽睆骞曠敾鐨勪腑绾裤�佽竟绾裤��
         *   鎷愮偣鏍囨敞鍏ㄦ槸瀹冧骇鍑虹殑閭ｄ竴浠姐�� */
#if TRACK_CPU1_ENABLE
        ipc_run(IPC_CMD_PHASE2, mode2);
#else
        search_mode = (SearchMode_t)mode2;
        track_frame_phase2();
#endif

        /* 杩欓噷鎷垮埌鐨勬槸**瑁稿��**锛氭椂闂存护娉㈢粺涓�鏀惧湪绗� 6.5 姝ワ紙鍒ゆ嵁瑕佺敤鏈抚鍒氱畻濂界殑
         * track_in_ring锛岄偅涓綅鍦ㄧ 6 姝ユ墠鏇存柊锛夛紝鍒湪杩欎竴鏀噷鎻愬墠婊や竴閬嶃��
         * 鈽� 2026-10-11 璧峰亸绂荤殑鍙栨暟婧愭槸 ImageDeal[]锛堝弬鑰冨伐绋嬮偅寮犻�愯缁撴灉琛級锛�
         *   濉厖鍙戠敓鍦� search.c 鐨� calculate_midline_deviation() 鍐呴儴 鈥斺��
         *   銆岄�愯琛� 鈫� publish_imagedeal_edges() 鈫� dev_from_deal()銆嶈繛鐫�鍋氬畬锛�
         *   鍥犱负閭ｅ紶琛ㄨ璇荤殑閫愯杈圭晫鏁扮粍鏄� search.c 閭ｄ袱涓嚱鏁拌嚜宸辩殑灞�閮ㄩ噺
         *   锛坱rack.c 鐨� left_line/right_line 鏄� static锛岃法鏂囦欢璇讳笉鍒帮級銆�
         *   鍙傝�冨伐绋嬫槸鎶婂畠褰撲綔 Track_Frame 閲岀殑鐙珛涓�姝ヨ皟鐨勶紝浣嶇疆绛変环锛�
         *   琛ョ嚎涔嬪悗銆佸亸宸箣鍓嶃�傚崄瀛楅偅鏉¤矾鍚岀悊锛岃 cross_follow() 绗� 5 姝ャ��
         *   杩欓噷锛坱rackline锛変笉闇�瑕佸啀鍔犱竴鍙ヨ皟鐢ㄣ�� */
        deviation = calculate_midline_deviation();
    }

    /* ---- 6. 鐜矝鍋忕疆 ----
     *
     * 7 鏉″亸缃兘鏄�"骞呭��"锛堥潪璐熴�佸崟浣� = 鍋忓樊鍙ｅ緞鍍忕礌锛夛紝**宸﹀彸鐜矝鍏辩敤涓�濂楋紝
     * 鏂瑰悜鍦ㄨ繖涓�娈甸噷鐢ㄦ璐熷彿鍖哄垎**锛氬乏鐜矝閭ｅ嚑涓姸鎬佸彇璐熷彿锛堝乏鍋忥級锛屽彸鐜矝
     * 鍙栨鍙凤紙鍙冲亸锛夈�傝彍鍗曠殑 ring 瀛愰〉鏀圭殑灏辨槸杩� 6 涓彉閲忥紙track.h 鐨�"鐜矝鍋忕疆"
     * 涓�鑺傛妸瀹冧滑鍜岀幆宀涚姸鎬佷竴涓�鍒椾簡鍑烘潵锛夛紝鏀瑰畬涓嬩竴甯ц鍒扮殑灏辨槸鏂板�笺��
     * 鈽� inlost / riselst 鏄涪澶卞惊绾夸晶杈圭晫鏃剁殑杩藉姞閲忥細宸︾幆宀涘噺锛屽彸鐜矝鍔犮��
     *   inlost 鍦ㄧ幆鍐呭惊绾块攣瀛樺悗浠� inif 杩藉姞锛況iselst 鍦ㄥ叆鍙ｅ洖鍗囨椂浠� rise 杩藉姞銆�
     *
     * 鐜唴涓嶅啀鍔�"璐村唴鍦�"鐨勫ぇ鍋忕疆 鈥斺�� 鍋忕疆浼氳杞︿綋绂诲紑鐜亾涓嚎锛�
     * 鐜唴鐨勪腑绾挎湰鏉ュ氨鐢遍�愯鏍囧畾瀹藉害鍜屽彲瑙佽竟鐣岀畻鍑烘潵锛岃繖鏉′腑绾垮氨鏄幆閬�
     * 姝ｄ腑锛涘啀鍙犱竴涓浐瀹氬乏鍋忥紙鍘熷疄鐜板浐瀹� -inside_dyn_bias锛�8~25 鍍忕礌锛夌瓑浜�
     * 浜轰负鎶婅溅寰�鍐呭湀鍘嬨�俴p=15 鏃� 25 鍍忕礌 鈮� 375 宸�燂紙婊¤埖 800 鐨勮繎涓�鍗婏級锛�
     * 杞︿綋蹇呯劧璐寸潃鍐呭湀璧般�佷笉鍦ㄤ腑绾夸笂銆傛墍浠ラ粯璁ゅ�奸兘鏄皬閲忥紙9~28锛夛紝鐪熻
     * "璐村唴鍦堜繚杈圭晫鍙"缁� 5~10 灏卞銆�
     */
    bias_to_apply = 0.0f;

    /* ---- 椤轰究瀹氫笅"鏈抚鍦ㄤ笉鍦ㄧ幆宀涗笂"锛坱rack_in_ring锛岃 track.h锛� ----
     * 鈽� 杩欓噷灏辨槸"鍝簺鐘舵�佺畻鐜矝"鐨�**鍞竴**鍒楄〃锛氫笅闈㈣繖涓� switch 閫愭潯鍒椾妇鐜矝
     *   鐘舵�侊紝鍏堥粯璁ゆ寜鐜矝绠楋紙1锛夛紝鍑℃槸闈炵幆宀涚殑鐘舵�侊紙NORMAL銆佷互鍙� 2026-10-12 璧�
     *   鐨� CROSS锛夐兘瑕佸湪鑷繁閭ｄ竴鏀噷鏄惧紡缃洖 0 鈥斺�� 浠ュ悗寰� switch 閲屽姞鐜矝鐘舵�侊紝
     *   杩欎竴浣嶈嚜鍔ㄨ窡鐫�瀵癸紙鏂扮姸鎬佷笉娓呭氨鏄�"绠楃幆宀�"锛夛紝涓嶇敤鍐嶅幓鍒琛ヤ竴鍙ャ��
     *   鈽� 娉ㄦ剰鍒啀浠ヤ负"default 浼氬厹浣� CROSS"锛欳ROSS 鏈夎嚜宸辩殑 case锛屼笉璧� default锛�
     *     鎵�浠ュ畠鐨� track_in_ring = 0 蹇呴』鍦ㄨ嚜宸遍偅涓�鏀噷鍐欙紙瑙佷笅闈� CROSS 閭ｄ竴鏀級銆�
     *   鈽� 鍚岀悊 2026-10-14 璧蜂袱涓� DETECT 鐨� case 涔熻鍒や竴娆★細**鍏ュ満闈欓粯鏈�**閲�
     *     鍚屽睘闈炵幆宀涳紙track_in_detect_hold()锛夛紝瑙� track.h 鐨�
     *     RING_DETECT_HOLD_FRAMES銆�
     * 鈽� 宸﹀彸鍑虹幆纭鍧囦繚鐣欑幆宀涙爣蹇楋紝鍋忕疆鍒嗗埆涓� +found / -found銆� */
    track_in_ring = 1;

    switch (track_state)
    {
    case TRACK_STATE_ENTRY_LEFT_DETECT:
        /* 鍏ュ彛妫�娴嬶細鍙冲亸锛岀揣璺熷彸杈圭晫銆�
         * 鈽� 鍏ュ満闈欓粯鏈熶笉鍔犺繖鏉″亸缃�佷篃涓嶆寜鐜矝绠楋紙track_in_ring = 0锛夆�斺�� 閭ｅ嚑甯�
         *   鏄� NORMAL 寰嚎锛屽熀閫� / PD 绯绘暟 / 鍋忓樊鏃堕棿婊ゆ尝閮借窡鐫�鍥炴甯搁偅涓�濂�
         *   锛堣 track.h 鐨� RING_DETECT_HOLD_FRAMES 鍜� track_in_detect_hold()锛夈�� */
        if (track_in_detect_hold())
        {
            bias_to_apply = 0.0f;
            track_in_ring = 0;
        }
        else
        {
            bias_to_apply =  ring_bias_detect;
        }
        break;
    case TRACK_STATE_ENTRY_RIGHT_DETECT:
        /* 鍙崇幆宀涘叆鍙ｆ娴嬶細鍚屼竴濂楀�硷紝宸﹀亸锛岀揣璺熷乏杈圭晫锛堥潤榛樻湡鍚屼笂锛夈�� */
        if (track_in_detect_hold())
        {
            bias_to_apply = 0.0f;
            track_in_ring = 0;
        }
        else
        {
            bias_to_apply = -ring_bias_detect;
        }
        break;
    case TRACK_STATE_ENTRY_LEFT_RISE:
        /* 鐜矝寰乏绾匡細璧扮幆閬撲腑绾匡紙骞呭�� 0 = 涓ユ牸璧颁腑绾匡級 */
        bias_to_apply = -ring_bias_rise;
        /* 鈽� 2026-10-05 鍔狅細鏈抚**娌℃壘鍒板乏杈圭晫**鏃跺啀寰�涓嬪噺涓�鏉★紙鑿滃崟閲岀殑
         *   riselst锛屽箙鍊笺�侀潪璐燂紝鎵�浠ヨ繖閲屾槸"鍑�" = 鏇村乏鍋忥級銆�
         *   鍜� LEFT_INSIDE 閭ｆ潯 inlost 鏄悓涓�涓�濊矾锛屽彧鏄寕鍦ㄥ惊宸︾嚎鐨�
         *   **鍏ュ彛鍥炲崌**闃舵銆備互鍓嶈繖涓�鏀牴鏈蛋涓嶅埌 鈥斺�� 涓㈢嚎鏃剁 3 姝ョ殑鐘舵�佹満
         *   宸茬粡鎶� track_state 鏀规垚 ENTRY_LEFT_DETECT 浜嗭紝绗� 6 姝ヨ鍒扮殑鑷劧鏄�
         *   DETECT銆傜幇鍦ㄧ姸鎬佹満涓㈢嚎鐣欏湪 RISE锛堣绗� 3 姝� ENTRY_LEFT_RISE 閭ｄ竴鏀級锛�
         *   杩欓噷鎵嶇涓�娆¤兘璇诲埌 "RISE + !left_ok"銆�
         *   宸﹁竟鐣屼竴鎵惧埌锛坙eft_ok 涓虹湡锛夊氨涓嶅啀鍑忚繖涓�鏉★紝鍥炲埌涓婇潰 -rise 鐨勬甯�
         *   寰嚎 鈥斺�� 涔熷氨鏄涓嶄涪绾挎椂閫愬抚琛屼负鍜屼笉鍔犲畠涔嬪墠瀹屽叏涓�鏍枫�� */
        if (!left_ok)
        {
            bias_to_apply -= ring_bias_riselost;
        }
        break;
    case TRACK_STATE_ENTRY_RIGHT_RISE:
        /* 闀滃儚宸� RISE锛氭甯稿彸鍋忥紝涓㈠彸杈圭晫鏃跺啀杩藉姞 riselst銆� */
        bias_to_apply = ring_bias_rise;
        if (!right_ok)
        {
            bias_to_apply += ring_bias_riselost;
        }
        break;
    case TRACK_STATE_LEFT_INSIDE:
        /* 鐜唴 */
        bias_to_apply = -ring_bias_in;
        /* 寰乏绾挎ā寮忥紙鍙宠竟鐣屾姌浜嗐�佹敼寰乏绾匡級涔嬪悗鎺ㄧ炕涓婇潰鐨勶紝棰濆宸﹀亸銆�
         * 鈽� 鍘熸潵鏄啓姝荤殑 -15锛岀幇鍦ㄤ篃鏄彍鍗曢噷鑳借皟鐨勪竴鏉★紙鍚嶅瓧 inif锛夈�� */
        if(left_follow_mode)
        {
            bias_to_apply = -ring_bias_inif;
            /* 鈽� 2026-09-27 鍔狅細寰乏绾挎ā寮忛噷**鏈抚娌℃壘鍒板乏杈圭晫**鐨勮瘽锛屽啀寰�涓�
             *   鍑忓幓涓�鏉★紙鑿滃崟閲岀殑 inlost锛屽箙鍊笺�侀潪璐燂紝鎵�浠ヨ繖閲屾槸"鍑�" =
             *   鏇村乏鍋忥級銆�
             *
             *   涓轰粈涔堟槸"娌℃壘鍒板乏杈圭晫"锛氬惊宸︾嚎妯″紡涓嬪乏杈圭晫鏄敮涓�鍙俊鐨勪緷鎹紝
             *   鍙宠竟鐣屾湰鏉ュ氨鏄寜鍥哄畾鍗婂浠庡乏杈规帹鍑烘潵鐨勩�傚乏杈圭晫涓�涓細
             *     路 fill_missing_bound() 鏃犱腑鐢熸湁涓嶄簡锛堝畠鏄嬁宸︽帹 鍙筹紝宸︽病浜�
             *       灏辨病涓滆タ鍙帹锛夛紝鍙宠竟鐣屼篃璺熺潃娌℃湁锛�
             *     路 calculate_midline_deviation() 涓よ竟閮藉彇涓嶅埌 鈫� 閭ｄ竴琛屾病涓嚎
             *       鈫� 鍋忓樊鍥� 0锛堟暣涓绐楅兘娌′腑绾挎椂锛夛紝杞︽寜褰撳墠鏈濆悜鐩寸潃鍐诧紱
             *     路 涓嬩竴甯у乏杈圭晫鍥炴潵涓�鐐广�佸張琚ˉ绾胯鍒欐斁澶ф垚鍋囧彸杈圭晫锛�
             *       杞﹀氨寰潃杩欐潯鍋囩嚎鏉ュ洖鎽� 鈥斺�� 杩欐鏄幆鍐呮渶鍗遍櫓鐨勪竴娈点��
             *   澶氬噺涓�鏉℃槸"宸﹁竟鐣屽洖鏉ヤ箣鍓嶅厛寰�閲屼晶鍘嬩竴鐐�"鐨勫厹搴曪紱宸﹁竟鐣屼竴
             *   鎵惧埌锛坙eft_ok 涓虹湡锛夊氨**涓嶅啀鍑忚繖涓�鏉�**锛屽洖鍒颁笂闈㈤偅鏉� inif 鐨�
             *   姝ｅ父寰嚎 鈥斺�� 涔熷氨鏄涓嶄涪绾� 鏃堕�愬抚琛屼负鍜屼笉鍔犲畠涔嬪墠瀹屽叏涓�鏍枫��
             *
             *   鈽� left_ok 鏄�**鏈抚宸﹁竟鐣屾壘鍒版病鏈�**锛氬畠鍦ㄧ 2 姝ョ敱
             *     is_edge_valid(left_findflag, L_edge_count) 绠楀嚭锛堣捣鐐规壘鍒� +
             *     鐐规暟 鈮� 15锛夛紝閲忕殑灏辨槸鍏偦鍩熼偅鏉″乏杈圭晫锛岃�岀 4 姝ュ惊宸︾嚎
             *     锛圫EARCH_MODE_LEFT锛夎蛋鐨勫乏杈圭晫鐖嚎涓庣 2 姝ワ紙SEARCH_MODE_
             *     MIDDLE锛�**鏄悓涓�娈典唬鐮�**锛岀粨鏋滈�愮偣鐩稿悓 鈥斺�� 鎵�浠ヨ繖閲岀洿鎺ョ敤
             *     left_ok锛屼笉鐢ㄥ啀閲嶆悳涓�娆°�� */
            if (!left_ok)
            {
                bias_to_apply -= ring_bias_inlost;
            }
        }
        break;
    case TRACK_STATE_RIGHT_INSIDE:
        bias_to_apply = ring_bias_in;
        if (left_follow_mode)
        {
            bias_to_apply = ring_bias_inif;
            if (!right_ok)
            {
                bias_to_apply += ring_bias_inlost;
            }
        }
        break;
    case TRACK_STATE_EXIT_LEFT_FOUND:
        /* 鍑虹幆宸﹁竟鐣屽凡纭锛氬彸鍋忥紝绱ц窡鍙宠竟鐣� */
        bias_to_apply =  ring_bias_found;
        break;
    case TRACK_STATE_EXIT_RIGHT_FOUND:
        /* 闀滃儚宸﹀嚭鍙ｅ亸缃細宸﹀亸锛岀揣璺熷乏杈圭晫銆� */
        bias_to_apply = -ring_bias_found;
        break;
    case TRACK_STATE_CROSS:
        /* 鍗佸瓧锛氫繚鐣欑幇鏈�+5杞悜鍋忕疆锛�
         * 浣�**浠嶇劧鏄�"闈炵幆宀�"鐘舵��** 鈥斺�� 蹇呴』鏄惧紡鎶� track_in_ring 娓� 0銆�
         * 鈽� 涓轰粈涔堥渶瑕佽繖涓�鍙ワ細track_in_ring 鍦� switch 涔嬪墠琚疆 1锛堜笂闈級锛屽彧鏈�
         *   default 閭ｆ敮浼氭敼鍥� 0锛涜�� CROSS 鏈夎嚜宸辩殑 case銆�**涓嶈蛋 default**锛�
         *   婕忎簡杩欎竴鍙ュ畠灏变細鎷跨幆宀涢偅涓�濂� 鈥斺�� 鍩洪�熷彉 rspd銆丳D 鐢� kp_ring/kd_ring銆�
         *   鍋忓樊杩樹笉杩� devfilt锛屽拰 track.h / 涓嬮潰 default 鏀�"0 = NORMAL / CROSS"
         *   鐨勬枃妗ｅ彛寰勫涓嶄笂锛堥偅鏄湰 switch 涔嬪**鍞竴**瀹氫箟"鍝簺鐘舵�佺畻鐜矝"鐨勫湴鏂癸級銆�
         * 鈽� 2026-10-12 淇細杩欎竴鍙ュ氨鏄�"鍗佸瓧鐢ㄥ拰 NORMAL 涓�鏍风殑鍩洪��/PD/婊ゆ尝"鐨勫紑鍏炽�� */
        bias_to_apply = 0;
        track_in_ring = 0;
        break;
    default:
        /* NORMAL锛堜互鍙婁互鍚庢柊澧炪�佹病鍦ㄤ笂闈㈢殑 switch 閲屽垪鍑虹殑鐘舵�侊級锛氫笉鍔犲亸缃紝
         * **鍥炴甯搁偅涓�濂�**锛圥D 鍜屽熀閫熼兘鍥炴甯革級銆� */
        bias_to_apply = 0.0f;
        track_in_ring = 0;
        break;
    }

    /* ---- 鍋忕疆鐩存帴鎶樿繘 deviation锛�2026-10-12 鏀癸細鐜矝鎸夋甯稿惊杩硅蛋锛�----
     *
     * 鐜矝鍋忕疆涓嶅啀鍗曠嫭浜ょ粰鎺у埗渚э紝鑰屾槸鍦ㄨ繖閲屽氨鍔犺繘 deviation 鈥斺�� 涔嬪悗瀹冨拰鐩告満
     * 鍋忓樊璧�**鍚屼竴鏉¤矾**锛歅 椤癸紙瑁稿�硷級銆佸熀閫熼棬闄愶紙cpu0_main.c锛夈�佸悗杞樊閫熷垽鎹�
     * 锛坉iff_turn_control锛夛紝鍏ㄩ儴涓�瑙嗗悓浠併��
     * 涔熷氨鏄鐜矝閭ｅ嚑涓姸鎬佷笉鍐嶆湁"鍋忕疆鍙粡 kp 鍑哄姏"鐨勭壒娈婂彛寰勩��
     *
     * 鈽� **D 椤癸紙kd锛変緥澶�**锛�2026-10-13 鏀癸級锛氭姌杩涙潵鐨勮繖浠藉亸缃彟澶栧瓨涓�浠藉埌
     *   deviation_bias锛屾帶鍒朵晶绠� D 椤规椂鍐嶅噺鎺� 鈥斺�� 涔熷氨鏄� kd 寰垎鐨勩�佸拰鑷�傚簲 kd
     *   绠楀箙搴︾敤鐨勯兘鏄�**绾浉鏈哄亸宸�**銆備负浠�涔堜笉璁╁畠杩� D锛歜ias_to_apply 鏄樁璺冪殑
     *   鈥斺�� NORMAL(0) 鈫� L_DET(+28) 鏄� +28锛孡_DET(+28) 鈫� L-RING(-9) 鏄� -37锛�
     *   鍑虹幆鍥� NORMAL 鍙堟槸 +28锛涗竴杩� D 椤硅繖浜涘彴闃跺氨琚� kd 寰垎涓�娆★紝kd=22锛堥粯璁わ級
     *   鏃跺叆鐜偅涓�甯х害澶氬嚭 22脳37 鈮� 800 PWM 鐨勫亣宸�燂紝姝ｅソ鐮稿湪鍏ョ幆鏈�瑕佺揣鐨勬椂鍒汇��
     *   鍋忕疆杩� P銆佷笉杩� D 灏辨槸鍙傜収宸ョ▼锛坰mart-car-main锛夌殑鍙ｅ緞锛岀悊鐢卞拰瀹冧竴鏍枫��
     *   锛�2026-10-12 ~ 10-13 閭ｇ増鎺ュ彈杩囪繖涓�涓嬶紝鐜板湪鏀瑰洖鏉ャ�傦級
     *
     * 鈽� 杩欓噷涓�娆℃�у彇鏁达細bias_to_apply 鏄� float锛堣彍鍗曢噷閭� 8 鏉″亸缃氨鏄� float锛夛紝
     *   deviation 鏄� int16銆傚�兼槸鏁存暟銆佽彍鍗曟闀挎槸 1锛屽彇鏁存病鏈夌簿搴︽崯澶便��
     *   deviation_bias 鍜� deviation 鐢�**鍚屼竴娆″彇鏁�**鐨勫�硷紝鎵�浠ヤ袱鑰呯浉鍑忕簿纭繕鍘�
     *   鍑虹函鐩告満鍋忓樊锛屼笉浼氬樊涓�涓� LSB銆� */
    deviation_bias = (int16)bias_to_apply;
    deviation = (int16)((float)deviation + bias_to_apply);

    /* ---- 6.2 rise / in 闃舵鐨勬柟鍚戜竴鑷存�ч挸浣嶏紙2026-10-14 鍔狅級 ----
     *
     * 鐜矝鐨� rise锛圗NTRY_*_RISE锛夊拰 in锛�*_INSIDE锛変袱涓樁娈碉紝杞﹁韩搴斿綋**鎭掑畾鏈�
     * 鐜矝鍐呬晶**鎵撴柟鍚戯細鍙崇幆宀涗竴璺彸鍋忋�佸乏鐜矝涓�璺乏鍋� 鈥斺�� 绗� 6 姝ョ粰鐨勯偅浜涘亸缃�
     * 锛坮ise 鏄� 卤ring_bias_rise銆乮n 鏄� 卤ring_bias_in锛屼涪杈规椂鍐嶅彔 卤riselst / inlost锛�
     * 灏辨槸涓烘缁欑殑銆�
     *
     * 浣嗙浉鏈哄亸宸湪杩欎袱涓樁娈典細鎶栵紙琛ョ嚎鍦ㄤ腑绾块檮杩戞潵鍥炴寫銆佷涪绾垮抚鍏滃簳鎹㈢嚎锛夛紝鍋跺皵
     * 浼氭妸**鎬诲亸宸�**椤跺埌鍙嶆柟鍚� 鈥斺�� 閭ｄ竴甯ц溅灏辨湞鐜矝澶栦晶鎵撲竴涓嬶紝姝ｅソ鐮稿湪鏈�瑕佺揣鐨�
     * 鍏ョ幆 / 鐜唴寰嚎鏃跺埢銆�
     *
     * 鍒ゆ嵁鐢�**鎬诲亸宸�**锛堝凡鍚亸缃紝鍜� P 椤� / 鍩洪�熼棬闄� / 宸�熷垽鎹悓鍙ｅ緞锛夛紝鏂瑰悜涓嶇
     * 灏�**鐩存帴缃� 0** 鈥斺�� 涓嶆槸娌跨敤涓婁竴甯с�佷篃涓嶆槸鍙栧弽鍙凤紝鍙槸"杩欎竴甯т笉鎵撹繖涓柟鍚�"锛�
     *   ENTRY_RIGHT_RISE / RIGHT_INSIDE 閲� deviation < 0锛堣宸︽嫄锛夆啋 0锛�
     *   ENTRY_LEFT_RISE  / LEFT_INSIDE  閲� deviation > 0锛堣鍙虫嫄锛夆啋 0銆�
     * 鏂瑰悜绾﹀畾锛歞eviation 姝� = 涓嚎鍋忓彸 = 鍙虫嫄锛堣鏈枃浠堕《閮� deviation 鐨勮鏄庛��
     * 浠ュ強 control.c 閲�"鍋忓樊涓烘 鈫� 鍙宠疆鏄唴杞�"锛夈��
     *
     * 鈽� 鍙敼 deviation锛�**涓嶅姩 deviation_bias**锛氱疆 0 涔嬪悗鎺у埗渚х畻鐨勭函鐩告満鍋忓樊
     *   = 0 - deviation_bias 鏄釜甯搁噺锛堟湰鐘舵�佺殑鍋忕疆锛夛紝鍋忓樊鏈韩涔熶笉鍐嶉┍鍔� P 椤�
     *   鈥斺�� 姝ｆ槸"杩欎竴甯т笉鎵撴柟鍚�"鎯宠鐨勬晥鏋溿��
     * 鈽� 鎺掑湪绗� 6 姝ヤ箣鍚庛�乣*track_raw_deviation()` 涔嬪墠锛歅 椤硅鐨勬槸閭ｄ唤瑁稿�硷紝
     *   蹇呴』璁╁畠璇诲埌鐨勪篃鏄疆 0 鍚庣殑鍊硷紝鍚﹀垯"缃� 0"鍙敼浜� Final 鍊笺�丳 椤圭収鏍峰弽鍚戙��
     * 鈽� 鍙綔鐢ㄤ簬 rise / in 鍥涗釜鐘舵�侊紱**detect / found 涓嶉挸**锛堣繖涓ゆ鐨勫亸宸柟鍚�
     *   鏈潵灏辫璺熺潃杞﹂亾璧帮紝鏄� 2026-10-14 瀹氱殑鍙ｅ緞锛夈��
     * 鈽� 閽充綅閭ｄ竴甯ф妸"涓嶈寰�鍝竟鎵�"璁拌繘 dev_clamp_dir 鈥斺�� 缃� 0 鍙尅寰椾綇 P 椤癸紝
     *   D 椤逛細鑷繁椤朵竴璁板弽鐨勶紙瑙侀偅棰楀彉閲忕殑娉ㄩ噴锛夈��*/
    dev_clamp_dir = 0;
    if ((track_state == TRACK_STATE_ENTRY_RIGHT_RISE ||
         track_state == TRACK_STATE_RIGHT_INSIDE) && deviation < 0)
    {
        deviation = 0;
        dev_clamp_dir = 1;      /* 鍙崇幆宀涜閽筹細鏈抚涓嶈寰�宸︽墦 */
    }
    else if ((track_state == TRACK_STATE_ENTRY_LEFT_RISE ||
              track_state == TRACK_STATE_LEFT_INSIDE) && deviation > 0)
    {
        deviation = 0;
        dev_clamp_dir = -1;     /* 宸︾幆宀涜閽筹細鏈抚涓嶈寰�鍙虫墦 */
    }

    /* P项使用本帧裸偏差；切换时不增加舵量滤波或限速。 */
    *track_raw_deviation() = deviation;

    /* 原有devfilt仅用于稳态。NORMAL / CROSS切换当帧跳过滤波，
     * 直接用当前值更新记忆，避免旧算法的偏差延续到下一帧。 */
    if (!track_in_ring)
    {
        if (!dev_filter_have ||
            (state_at_frame_start == TRACK_STATE_NORMAL && track_state == TRACK_STATE_CROSS) ||
            (state_at_frame_start == TRACK_STATE_CROSS && track_state == TRACK_STATE_NORMAL))
        {
            dev_filter_out = deviation;
            dev_filter_have = 1;
        }
        else
        {
            int16 w = (int16)(dev_filter_last_pct + 0.5f);
            dev_filter_out = (int16)(((int32)w * dev_filter_out
                                      + (100 - w) * (int32)deviation
                                      + 50) / 100);
        }
        deviation = dev_filter_out;
    }
    else
    {
        dev_filter_out = deviation;
        dev_filter_have = 1;
    }
    /* ---- 7. 灞忓箷鏄剧ず锛堣皟璇曠敤锛� ----
     *
     * 鈽� 鏁村潡閮藉綊"灞忓箷鏄剧ず"瀛愰〉鐨� **img** 寮�鍏崇锛坢enu.h 鐨�"灞忓箷鏄剧ず"涓�鑺傦級锛�
     *   涓嬮潰杩� 5 涓皟鐢ㄧ敾鐨勯兘鏄�**鍥惧儚鍖�**锛坸 0..93 / y 0..59锛夆�斺�� 浜屽�煎浘鏈韩锛�
     *   浠ュ強鍘嬪湪瀹冧笂闈㈢殑鍙犲姞灞傦紙杈圭嚎鐐� / 涓嚎 / 鎷愮偣鏍囨敞 / 鍗佸瓧鎵嚎缁撴灉锛夈��
     *   img = 0 鏃惰繖涓�鏁村潡閮戒笉鐢伙紝鍥惧儚鍖哄氨鐣欑櫧锛堥偅鍑犺璇绘暟鍦� y=64 浠ヤ笅锛屼笉鍦�
     *   杩欏潡閲岋紝鐢� cpu0_main.c 鎸� dbg 寮�鍏冲彟澶栫锛夈��
     * 鈽� 鍏虫帀鏃朵笉浼氱暀娈嬪瓧锛歩mg 鍙兘鍦ㄨ彍鍗曢噷鏀癸紝鑰岄��鍑鸿彍鍗曢偅涓�鏀細鏁村睆
     *   tft180_clear()锛堣 menu.c 鐨� MENU_ROW_BACK 閭ｄ竴鏀級銆�
     * 鈽� 杈圭晫锛歞raw_cross_lines() 鍙湪 CROSS 璧帮紝draw_center_line() 涓ゆ潯鏀矾閮�
     *   瑕� 鈥斺�� 鎵�浠� gate 鏄寘浣�**鏁村潡**锛屼笉鑳藉彧鍖呭叾涓竴鏀紙閭ｆ牱涓嚎杩樹細鐢诲湪
     *   宸茬粡涓嶅啀鍒锋柊鐨勬棫鍥句笂锛夈��
     * 鈽� 椤跺眰娌℃湁 img/dbg 涔嬪鐨勪笢瑗胯鐢伙細璺戣溅椤电殑璇绘暟鍦� cpu0_main.c銆� */
    if (menu_show_image())
    {
        /* 搴曞浘浜岄�変竴锛歮enu_show_gray() 涓� 1 鏃剁敾**浜屽�煎寲鍓�**鐨勫師濮嬬伆搴﹀浘
         * 锛坉isp 瀛愰〉鐨� gray锛�2026-10-12 鍔狅級锛屽惁鍒欑収鏃х敾浜屽�煎浘銆�
         * 鈽� 鏈伐绋�**娌℃湁**"璇诲浘鏈熼棿涓嶆斁琛岄噰闆�"閭ｉ亾闂紙track_camera_busy 閭ｅ锛夛紝
         *   mt9v03x_image 鏄� DMA 涓�鐩村湪鍐欑殑娲荤紦鍐插尯锛屾墍浠ョ伆搴﹀浘涓婂伓灏斾細鐪嬪埌涓�鏉�
         *   妯悜鎾曡 鈥斺�� 鍙奖鍝嶈繖涓�寮犺皟璇曞浘锛堜簩鍊煎寲鏄� phase1 閲屽彟澶栬鐨勶級銆�
         *   鐪熻鍦ㄦ簮澶翠笂娑堟帀锛屽緱鍏堢粰鎽勫儚澶村姞閭ｉ亾闂紝涓嶅湪杩欐潯鏀瑰姩鐨勮寖鍥村唴銆� */
        tft180_show_gray_image(0, 0,
            (uint8*)(menu_show_gray() ? (void*)mt9v03x_image : (void*)binary_img),
            MT9V03X_W, MT9V03X_H,
            MT9V03X_W / 2, MT9V03X_H / 2, 0);

        if (track_state == TRACK_STATE_CROSS)
        {
            /* CROSS 鐢诲崄瀛楁壂绾胯嚜宸辩殑缁撴灉锛氱孩/钃濆弻杈圭晫 + 涓ゆ潯鏈�闀跨櫧鍒椼��
             * 涓嚎锛堥粍锛変笉鍦ㄨ繖閲岀敾 鈥斺�� cross_follow() 姣忓抚閮芥妸閫愯涓嚎閾鸿繘
             * midline_by_row[]锛屼笅闈㈤偅鍙� draw_center_line() 鐢荤殑灏辨槸瀹炴椂涓嚎銆� */
            draw_cross_lines();
        }
        else
        {
            /* CROSS 涓嶈窇鍏偦鍩熸悳绾匡紝L_edge / R_edge 鏄笂涓�甯� NORMAL 鐨勬畫鐣欙紝
             * 鍐嶇敾瀹冧滑灏辨槸鐢昏繃鏈熻竟绾匡紱鎷愮偣鏍囨敞鍚岀悊锛坉etect_corner_by_edge() 鍦�
             * CROSS 閲屾病璺戯紝鏍囪浼氬仠鍦ㄦ棫鍊间笂锛夈�� */
            draw_edges();
            draw_detected_corners();
        }

        draw_center_line();

        /* 鍓嶇灮琛岋紙鑿滃崟 devrow 閫変腑鐨勯偅涓�琛岋紝2026-10-11 鍔狅級锛氬湪鍥惧儚鍖�
         * 妯潃鐢讳竴鏉＄嚎锛堥鑹叉槸鍒娌＄敤杩囩殑 DEV_ROW_COLOR锛岃 search.c 鐨�
         * draw_dev_row()锛夆�斺�� 涓�鐪肩湅鍑�"鍋忓樊浠庡摢涓�琛岃捣绠�"锛堝彇杩欎竴琛屽埌寰嚎璧峰琛屻�佷笁瑙掑姞鏉冿級銆�
         * 鈽� 涓ゆ潯鏀矾锛圕ROSS / 闈� CROSS锛夐兘瑕佺敾锛氬亸宸湪涓ょ鐘舵�佷笅閮借蛋
         *   dev_from_midline()銆佸彇鐨勬槸鍚屼竴涓� dev_servo_row()锛屾墍浠ユ爣绾夸篃搴斿綋
         *   涓ょ鐘舵�佷笅閮藉湪銆傛斁鍦� draw_center_line() 涔嬪悗 = 鐢诲湪鏈�涓婂眰锛�
         *   涓嶄細琚粍绾�/杈圭嚎鐩栦綇銆� */
        draw_dev_row();
    }

    /* ---- 8. 钃濈墮鍥炰紶杈圭晫鐐癸紙disp 瀛愰〉鐨� bt 寮�鍏筹紝2026-10-13 鍔狅級 ----
     * 鎶娿�屽墠鐬昏浠ヤ笅銆嶇殑 L_edge[] / R_edge[] 鐢ㄨ摑鐗欎覆鍙ｏ紙UART2锛孴X P10_5 /
     * RX P10_6锛�115200锛変互 ASCII 鏂囨湰鍙戝嚭鍘� 鈥斺�� 瀹炵幇銆佺嚎涓婃牸寮忋�佹埅鏂彛寰勯兘鍦�
     * search.c 鐨� bt_send_boundary() 鍑芥暟澶淬��
     * 鈽� 鎺掑湪**灞忓箷鏄剧ず閭ｄ竴鍧椾箣澶�**锛氬畠涓嶇敾灞忋�佷篃涓嶅弬涓庡惊绾匡紝鍙線澶栧彂鏁版嵁锛�
     *   寮�鍏冲叧鐫�锛堥粯璁わ級鏃跺嚱鏁伴噷绗竴鍙ュ氨杩斿洖锛屼竴涓瓧鑺傞兘涓嶅彂锛岄�愬抚琛屼负鍜屽姞瀹�
     *   涔嬪墠涓�瀛椾笉宸��
     * 鈽� CROSS 涓� bt_send_boundary() 鑷繁璺宠繃锛堝叓閭诲煙閭ｄ袱寮犺〃姝ゆ椂鏄畫鍊硷級銆�
     * 鈽� 瀹冩槸**闃诲**鍙戦�侊紝寮�鐫�璺戜細鎷栨參甯х巼 鈥斺�� 鍙湪瑕佺湅涓婁綅鏈烘椂寮�銆� */
    bt_send_boundary();
}
