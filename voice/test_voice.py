import unittest
from dialogue import Dialogue
from language import interpret,SHORT
from robot import START, BASE

class Tests(unittest.TestCase):
    def test_natural_ball_requests(self):
        for phrase in ['抓取蓝色的球','抓蓝色球','取蓝色的球','把蓝球拿起来','请帮我抓一颗蓝色的球']:
            self.assertEqual(interpret([phrase]).steps,('pick_blue',),phrase)
        for phrase in ['蓝色的球放回原地','把蓝色的球放下','放下蓝色的球','把刚才抓到的球放下',
                       '帮我把蓝球放地上','放下球','把球放回刚才的位置','把手里拿着的球放下']:
            d=Dialogue()
            d.completed(('pick_blue',))
            allowed=('ascend','place')
            self.assertFalse(d.hear([phrase],allowed).steps)
            self.assertEqual(d.hear(['执行'],allowed).steps,('place',),phrase)
            d.completed(('place',))
            self.assertFalse(d.holding)

    def test_release_guards(self):
        d=Dialogue()
        d.hear('放下球')
        self.assertFalse(d.pending)
        d.completed(('pick_blue',))
        for phrase in ['别放下蓝球','放下红色的球','把球放在桌上','放下蓝球或者红球',
                       ['放下球','放下红球'],['放下球','放下红球','放下蓝球']]:
            d.hear(phrase,('ascend','place'))
            self.assertFalse(d.pending,phrase)
        d.completed(('ascend',))
        d.hear('放下球',('descend',))
        self.assertFalse(d.pending)
        d.completed(('descend',))
        allowed=('place','finish_delivery')
        d.hear('把蓝球放回原地',allowed)
        self.assertFalse(d.pending)
        d.hear('就地放下球',allowed)
        self.assertEqual(d.pending,('place',))
        d.hear('把蓝球放到终点',allowed)
        self.assertEqual(d.pending,('finish_delivery',))

    def test_short_phrases(self):
        for action,phrase in SHORT.items():
            with self.subTest(phrase=phrase):
                allowed=START if action in START else (action,)
                d=Dialogue()
                d.hear([phrase],allowed)
                self.assertEqual(d.pending,(action,))
                self.assertEqual(d.hear(['执行'],allowed).steps,(action,))

    def test_short_alternatives(self):
        self.assertEqual(interpret(['请抓蓝色的小球','抓蓝球']).steps,('pick_blue',))
        for variants in [['左转','右转'],['左转','不要左转'],['抓蓝球','抓红球'],
                         ['蹲下','停下'],['上楼梯','下楼梯']]:
            self.assertEqual(interpret(variants).kind,'reject')

    def test_ambiguity_and_negation(self):
        for command in ['别抓蓝色的球','我没有让你上楼','你往后退了吗','同学正在转身','抓红球还是绿球',
                        '不可以下楼','蓝球在哪里','帮忙向右转45度','向前走三米','不要站起来',
                        '先坐下再去开灯','给我拿一个红色包','把蓝球和红球送到终点','今晚要下雨吗']:
            with self.subTest(command=command):
                self.assertEqual(interpret(command).kind,'reject')

    def test_corrections(self):
        self.assertEqual(interpret('向左转，不对，往右转').steps,('right',))
        self.assertEqual(interpret('帮忙把蓝球捡起来，改成红色').steps,('pick_red',))

    def test_ambiguity_in_audio(self):
        self.assertEqual(interpret(['向前走','不要向前走']).kind,'reject')
        self.assertEqual(interpret(['向前走','向后走']).kind,'reject')
        self.assertEqual(interpret(['布阵把球放下','不准把球放下']).kind,'reject')

    def test_negation_clears(self):
        d=Dialogue()
        d.hear('过来')
        d.hear('不要过来')
        self.assertFalse(d.hear('执行').steps)

    def test_followup(self):
        d=Dialogue()
        d.hear('帮我把球送到终点')
        self.assertFalse(d.hear('执行').steps)
        d.hear('绿色')
        d.hear('改成红色')
        self.assertEqual(d.hear('确认').steps,('deliver_red',))
        self.assertFalse(d.hear('执行').steps)

    def test_expiry(self):
        d=Dialogue()
        d.hear('先起立再左转',now=1)
        self.assertFalse(d.hear('执行',now=47).steps)

    def test_sequence(self):
        d=Dialogue()
        self.assertFalse(d.hear('先蹲下然后站起来再往右拐').steps)
        self.assertEqual(d.hear('执行').steps,('sit','up','right'))
        d.hear('先蹲下再向前走')
        self.assertFalse(d.pending)

    def test_state_constraint(self):
        d=Dialogue()
        for command in ('下楼','放下','把小球拿起来再放下'):
            d.hear(command,BASE)
            self.assertFalse(d.hear('执行',BASE).steps)
        d.completed(('pick_green',))
        d.hear('先上楼再下楼最后放下',('place','ascend'))
        self.assertEqual(d.hear('执行',('place','ascend')).steps,('ascend','descend','place'))

    def test_interrupt(self):
        d=Dialogue()
        d.hear('往左拐')
        self.assertTrue(d.hear('立即停下',busy=True).stop)
        self.assertFalse(d.hear('执行').steps)

    def test_repeat(self):
        d=Dialogue()
        d.completed(('come',))
        d.hear('再来一次')
        self.assertEqual(d.hear('确认').steps,('come',))

if __name__=='__main__':
    unittest.main()
