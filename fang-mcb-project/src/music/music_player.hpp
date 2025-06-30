#ifndef FANG_ROBOTICS_MCB_MUSIC_PLAYER_HPP
#define FANG_ROBOTICS_MCB_MUSIC_PLAYER_HPP
#include "isound_maker.hpp"
#include "song.hpp"

namespace music
{
    class MusicPlayer
    {
    public:
        MusicPlayer(const Song& song, ISoundMaker& soundMaker);

        void update();
    private:
        enum class State
        {
            SET_MUSIC_ELEMENT,
            PLAY_MUSIC_ELEMENT
        };


        void setMusicElement();
        void playMusicElement();

        State m_state{State::SET_MUSIC_ELEMENT};
        const Song& m_song;
        ISoundMaker& m_soundMaker;

    };
}
#endif