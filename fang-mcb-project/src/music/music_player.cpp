#include "music_player.hpp"
namespace music
{
    MusicPlayer::MusicPlayer(const Song& song, ISoundMaker& soundMaker)
    :   m_song{song},
        m_soundMaker{soundMaker}
    {
    }

    void MusicPlayer::update()
    {
        switch(m_state)
        {
            case State::PLAY_MUSIC_ELEMENT:
                playMusicElement();
            break;

            case State::SET_MUSIC_ELEMENT:
                setMusicElement();
            break;
        }
    }

}